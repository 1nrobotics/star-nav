// zsibot_link: Zhishen's L1 SDK (zsibot::ZsibotExecutor) as a program that
// reads commands on its standard input and writes the robot's state on its
// standard output, a line each. The driver (star_nav_zsibot/link.py) starts
// it and is the only one who talks to it.
//
// The SDK comes as a static library that cannot go into a shared one, so
// Python cannot load it; and a program of its own stops the robot when the
// driver is gone:
//
//   - no "s" line for --hold seconds: the sticks go to 0;
//   - the input ends (the driver ended or died): the sticks go to 0 and the
//     program ends; the same on SIGTERM, SIGINT and SIGHUP;
//   - a stick is never pushed further than --limit;
//   - only the commands of kAllowed are passed on: the SDK's stunts (jumps,
//     flips) cannot be asked for through this program.
//
// in    s <forward> <turn> <sideways>   the remote's sticks, each -1 to 1;
//                                       turn and sideways to the left
//       c <code>                        a command (zsibot::CmdCode)
//       q                               end
// out   zsibot_link <version>           once, first
//       state <39 numbers>              --rate times a second (print_state);
//                                       all 0 until the robot was heard once
//       about <text>                    when it changes
//       faults <text>                   when it changes
//       refused <code>                  a command that is not in kAllowed
//       error <text>                    the SDK threw
//
// The SDK's executor is not there until the robot has said which model it
// is: its constructor waits for that ("model is empty, please wait.." on the
// error output), for ever when there is no robot. So it is made in a thread
// of its own, and until it is there this program says so (a state of 0s:
// not connected), takes no command, and still ends when it is told to.
//
// Seen with the SDK of 2026-06-22: it sends sticks, and every command but
// the two for the control, only while the robot says that the SDK has the
// control. That goes for the emergency stop too.
//
// Nothing here decides anything about the robot beyond the rules above:
// when to ask for the control, to stand up or to walk is the driver's.

#include <poll.h>
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "zsibot_sdk/zsibot_api.h"

namespace
{
const int kVersion = 1;

// What the driver may ask of the robot. Not here: the stunts (0x01 to 0x0C),
// the lab and entertainment modes, and the control rights of other programs.
const zsibot::CmdCode kAllowed[] = {
    zsibot::CmdCode::CMD_EMERGENCY_STOP,       zsibot::CmdCode::CMD_STAND_UP,
    zsibot::CmdCode::CMD_SIT_DOWN,             zsibot::CmdCode::CMD_MOVE_MODE,
    zsibot::CmdCode::CMD_BALANCE_STAND_MODE,   zsibot::CmdCode::CMD_LOCK_MODE,
    zsibot::CmdCode::CMD_SLOW_SPEED,           zsibot::CmdCode::CMD_NORMAL_SPEED,
    zsibot::CmdCode::CMD_FAST_SPEED,           zsibot::CmdCode::CMD_REMOTE_CONTROL_RIGHT,
    zsibot::CmdCode::CMD_SDK_CONTROL_RIGHT,
};

volatile sig_atomic_t g_stop = 0;

// The SDK's executor, once its constructor has returned
std::unique_ptr<zsibot::ZsibotExecutor> g_dog;
std::atomic<bool> g_ready{false};
std::atomic<bool> g_failed{false};
std::string g_error;

void stop(int)
{
    g_stop = 1;
}

void give_up(int)
{
    _exit(0);
}

double now()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

template <size_t N>
void print(const std::array<zsibot::float32_t, N> &values)
{
    for (const float v : values) std::printf(" %.5g", static_cast<double>(v));
}

// One line of text: a line break in what the robot says would end ours
std::string flat(std::string text)
{
    for (char &c : text)
    {
        if (c == '\n' || c == '\r') c = ' ';
    }
    return text;
}

void print_state(const zsibot::ZsibotExecutor &dog)
{
    const zsibot::BatteryInfo battery = dog.GetBatteryInfo();
    const zsibot::SpeedInfo speed = dog.GetSpeed();
    std::printf("state %d %d %d %d %d %d %d %d %d %d %.5g %.5g %.5g", dog.IsConnected() ? 1 : 0,
                static_cast<int>(dog.GetFunctionMode()), static_cast<int>(dog.GetControlMode()),
                static_cast<int>(dog.GetMotionMode()), static_cast<int>(dog.GetMotionType()),
                static_cast<int>(dog.GetSpeedLevel()), static_cast<int>(dog.GetModel()),
                static_cast<int>(dog.GetPower()), static_cast<int>(dog.GetFaultInfo().size()), battery.error,
                static_cast<double>(battery.volt), static_cast<double>(battery.current),
                static_cast<double>(dog.GetTemperature()));
    print(dog.GetQuaternion());     // w x y z
    print(dog.GetRPY());
    print(dog.GetBodyGyro());       // rad/s
    print(dog.GetBodyAcc());        // m/s2
    print(dog.GetPosition());       // m
    print(dog.GetWorldVelocity());  // m/s
    print(dog.GetBodyVelocity());   // m/s
    std::printf(" %.5g %.5g %.5g %.5g\n", static_cast<double>(speed.speed),
                static_cast<double>(speed.angle_speed), static_cast<double>(speed.shift_speed),
                static_cast<double>(speed.angle));
}

std::string about(const zsibot::ZsibotExecutor &dog)
{
    const zsibot::VersionInfo version = dog.GetVersion();
    return flat("sn=" + dog.GetSn() + " name=" + dog.GetDevName() + " mc=" + version.mc_version +
                " task=" + version.dog_task_version);
}

std::string faults(const zsibot::ZsibotExecutor &dog)
{
    std::string text;
    for (const zsibot::FaultInfo &f : dog.GetFaultInfo())
    {
        text += (text.empty() ? "" : "; ") + f.module + "/" + f.submodule + " " +
                std::to_string(f.error_code) + " " + f.level + ": " + f.info;
    }
    return flat(text);
}

// The SDK's order: forward, turn, sideways, head; no button
void sticks(zsibot::ZsibotExecutor &dog, float forward, float turn, float sideways, float limit = 1.0f)
{
    const auto within = [limit](float v) { return v == v ? std::min(limit, std::max(-limit, v)) : 0.0f; };
    dog.SetRemote({within(forward), within(turn), within(sideways), 0.0f},
                  std::array<zsibot::float32_t, 14>{});
}

int usage()
{
    std::fprintf(stderr,
                 "zsibot_link [--ip 192.168.234.1] [--send-port 8081] [--recv-port 8080]\n"
                 "            [--role sdk|remote] [--rate 20] [--hold 0.3] [--limit 1]\n");
    return 2;
}
}  // namespace

int main(int argc, char **argv)
{
    std::string ip = "192.168.234.1";
    std::string role = "sdk";
    unsigned send_port = 8081;
    unsigned recv_port = 8080;
    double rate = 20.0;
    double hold = 0.3;
    double limit = 1.0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string name = argv[i];
        if (i + 1 >= argc) return usage();
        const char *value = argv[++i];
        if (name == "--ip") ip = value;
        else if (name == "--role") role = value;
        else if (name == "--send-port") send_port = static_cast<unsigned>(std::atoi(value));
        else if (name == "--recv-port") recv_port = static_cast<unsigned>(std::atoi(value));
        else if (name == "--rate") rate = std::atof(value);
        else if (name == "--hold") hold = std::atof(value);
        else if (name == "--limit") limit = std::atof(value);
        else return usage();
    }
    if ((role != "sdk" && role != "remote") || rate <= 0.0 || hold <= 0.0 || limit <= 0.0 || limit > 1.0)
        return usage();

    // A signal ends the loop, so that the sticks go to 0 first; and poll()
    // is not started again after it
    struct sigaction action = {};
    action.sa_handler = stop;
    for (const int sig : {SIGTERM, SIGINT, SIGHUP}) sigaction(sig, &action, nullptr);
    signal(SIGPIPE, SIG_IGN);  // the reader is gone: the input's end says so too

    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::printf("zsibot_link %d\n", kVersion);

    std::thread([=] {
        try
        {
            g_dog.reset(new zsibot::ZsibotExecutor(
                role == "sdk" ? zsibot::Role::ROLE_SDK : zsibot::Role::ROLE_REMOTE, ip, send_port, recv_port));
            g_ready = true;
        }
        catch (const std::exception &e)
        {
            g_error = flat(e.what());
            g_failed = true;
        }
    }).detach();

    try
    {
        std::string input, said_about, said_faults;
        bool moving = false;    // the last sticks sent were not all 0
        double sticks_at = 0.0; // when the driver last gave sticks
        double state_at = 0.0;
        bool open = true;
        while (open && !g_stop && !g_failed)
        {
            const bool ready = g_ready;
            pollfd in = {STDIN_FILENO, POLLIN, 0};
            if (poll(&in, 1, 10) > 0)
            {
                char buffer[512];
                const ssize_t n = read(STDIN_FILENO, buffer, sizeof(buffer));
                if (n <= 0) break;  // the driver is gone (or a signal came)
                input.append(buffer, static_cast<size_t>(n));
            }
            size_t end;
            while (open && (end = input.find('\n')) != std::string::npos)
            {
                std::istringstream line(input.substr(0, end));
                input.erase(0, end + 1);
                std::string word;
                line >> word;
                if (word == "s")
                {
                    // A line that is not three numbers (a "nan" is none) is a stop
                    float forward = 0.0f, turn = 0.0f, sideways = 0.0f;
                    if (!(line >> forward >> turn >> sideways)) forward = turn = sideways = 0.0f;
                    if (ready)
                    {
                        sticks(*g_dog, forward, turn, sideways, static_cast<float>(limit));
                        moving = forward != 0.0f || turn != 0.0f || sideways != 0.0f;
                        sticks_at = now();
                    }
                }
                else if (word == "c")
                {
                    int code = -1;
                    line >> code;
                    const auto command = static_cast<zsibot::CmdCode>(code);
                    if (std::find(std::begin(kAllowed), std::end(kAllowed), command) == std::end(kAllowed))
                        std::printf("refused %d\n", code);
                    else if (ready)
                        g_dog->SetCmd(command);
                }
                else if (word == "q")
                {
                    open = false;
                }
            }
            const double t = now();
            if (moving && t - sticks_at > hold)
            {
                sticks(*g_dog, 0.0f, 0.0f, 0.0f);
                moving = false;
            }
            if (t - state_at >= 1.0 / rate)
            {
                state_at = t;
                if (!ready)
                {
                    std::printf("state");
                    for (int i = 0; i < 39; ++i) std::printf(" 0");
                    std::printf("\n");
                    continue;
                }
                print_state(*g_dog);
                const std::string a = about(*g_dog);
                if (a != said_about) std::printf("about %s\n", (said_about = a).c_str());
                const std::string f = faults(*g_dog);
                if (f != said_faults) std::printf("faults %s\n", (said_faults = f).c_str());
            }
        }
        if (g_failed)
        {
            std::printf("error %s\n", g_error.c_str());
            std::fflush(stdout);
            _exit(1);
        }
        if (!g_ready)
        {
            // Nothing was ever sent, and the constructor does not come back
            std::fflush(stdout);
            _exit(0);
        }
        // Whoever ended it: the robot is not left with a stick pushed. More
        // than once, since a UDP packet may be lost
        for (int i = 0; i < 5; ++i)
        {
            sticks(*g_dog, 0.0f, 0.0f, 0.0f);
            usleep(20000);
        }
        // Should the executor not end, the program ends without it
        std::fflush(stdout);
        signal(SIGALRM, give_up);
        alarm(2);
        g_dog.reset();
    }
    catch (const std::exception &e)
    {
        std::printf("error %s\n", flat(e.what()).c_str());
        return 1;
    }
    return 0;
}
