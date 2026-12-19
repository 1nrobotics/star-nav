"""A bus without ROS: nodes in one process, on a clock the test moves.

    hub = Hub()
    LiteNav(hub.bus("lite_nav", max_vel=0.5))
    hub.bus("test").advertise("pose", "goal")(Pose(...))
    hub.run(10.0)

Values go from ``send`` to the callbacks as they are; nothing is copied or
turned into a message.
"""

from star_nav_lite.rosio import param_of


class Hub:

    def __init__(self):
        self.t = 0.0
        self.subscribers = {}
        self.timers = []  # [period, when next, callback]
        self.logs = []    # (level, text)
        self.globals = {}  # parameters by their full names, for global_param()

    def bus(self, name, **params):
        return LocalBus(self, name, params)

    def run(self, seconds, step=0.005):
        """Moves the clock on, calling the timers that come due."""
        end = self.t + seconds
        while self.t < end:
            self.t += step
            for timer in self.timers:
                if self.t + 1e-9 >= timer[1]:
                    timer[1] += timer[0]
                    timer[2]()


class LocalBus:
    version = 0
    threads = False

    def __init__(self, hub, name, params):
        self.hub, self.name, self.params = hub, "/" + name, params

    def _name(self, topic):
        if topic.startswith("~"):
            return self.name + "/" + topic.lstrip("~/")
        return topic if topic.startswith("/") else "/" + topic

    def argv(self):
        return []

    def param(self, name, default):
        return self.params.get(name, default)

    def global_param(self, name, default):
        return param_of(self.hub.globals, name, default)

    def now(self):
        return self.hub.t

    def subscribe(self, kind, topic, callback, sensor=False, latched=False, newest=False):
        self.hub.subscribers.setdefault(self._name(topic), []).append(callback)

    def advertise(self, kind, topic, latched=False):
        name = self._name(topic)

        def send(value):
            for callback in list(self.hub.subscribers.get(name, [])):
                callback(value)
        return send

    def timer(self, period, callback):
        self.hub.timers.append([period, self.hub.t + period, callback])

    def log(self, text, level="info"):
        self.hub.logs.append((level, text))

    def ok(self):
        return True

    def wait(self, seconds):
        self.hub.run(seconds)

    def spin(self, until=None):
        pass
