#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <iostream>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <math.h>
#include <nav_msgs/msg/odometry.hpp>
#include <star_nav_ros/ros.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <Eigen/Eigen>
#include <random>

using namespace std;

random_device rd;
// default_random_engine eng(4);
default_random_engine eng(rd()); 
uniform_real_distribution<double> rand_x;
uniform_real_distribution<double> rand_y;
uniform_real_distribution<double> rand_w;
uniform_real_distribution<double> rand_h;
uniform_real_distribution<double> rand_inf;

snr::Publisher<sensor_msgs::msg::PointCloud2> _all_map_pub;

int _obs_num;
double _x_size, _y_size, _z_size;
double _x_l, _x_h, _y_l, _y_h, _w_l, _w_h, _h_l, _h_h;
double _z_limit, _sensing_range, _resolution, _sense_rate, _init_x, _init_y;
double _min_dist;
double _start_clearance;  // keep obstacles away from the spawn point

int circle_num_;
double radius_l_, radius_h_, z_l_, z_h_;
double theta_;
uniform_real_distribution<double> rand_radius_;
uniform_real_distribution<double> rand_radius2_;
uniform_real_distribution<double> rand_theta_;
uniform_real_distribution<double> rand_z_;

sensor_msgs::msg::PointCloud2 globalMap_pcd;
pcl::PointCloud<pcl::PointXYZ> cloudMap;

void RandomMapGenerateCylinder() {
  pcl::PointXYZ pt_random;

  vector<Eigen::Vector2d> obs_position;

  rand_x = uniform_real_distribution<double>(_x_l, _x_h);
  rand_y = uniform_real_distribution<double>(_y_l, _y_h);
  rand_w = uniform_real_distribution<double>(_w_l, _w_h);
  rand_h = uniform_real_distribution<double>(_h_l, _h_h);
  rand_inf = uniform_real_distribution<double>(0.5, 1.5);

  rand_radius_ = uniform_real_distribution<double>(radius_l_, radius_h_);
  rand_radius2_ = uniform_real_distribution<double>(radius_l_, 1.2);
  rand_theta_ = uniform_real_distribution<double>(-theta_, theta_);
  rand_z_ = uniform_real_distribution<double>(z_l_, z_h_);

  // generate polar obs
  for (int i = 0; i < _obs_num && snr::ok(); i++) {
    double x, y, w, h, inf;
    x = rand_x(eng);
    y = rand_y(eng);
    w = rand_w(eng);
    inf = rand_inf(eng);

    if ((Eigen::Vector2d(x, y) - Eigen::Vector2d(_init_x, _init_y)).norm() <
        _start_clearance + w * inf / 2.0) {
      i--;
      continue;
    }

    bool flag_continue = false;
    for ( auto p : obs_position )
      if ( (Eigen::Vector2d(x,y) - p).norm() < _min_dist /*metres*/ )
      {
        i--;
        flag_continue = true;
        break;
      }
    if ( flag_continue ) continue;

    obs_position.push_back( Eigen::Vector2d(x,y) );
    

    x = floor(x / _resolution) * _resolution + _resolution / 2.0;
    y = floor(y / _resolution) * _resolution + _resolution / 2.0;

    int widNum = ceil((w*inf) / _resolution);
    double radius = (w*inf) / 2;

    for (int r = -widNum / 2.0; r < widNum / 2.0; r++)
      for (int s = -widNum / 2.0; s < widNum / 2.0; s++) {
        h = rand_h(eng);
        int heiNum = ceil(h / _resolution);
        for (int t = -20; t < heiNum; t++) {
          double temp_x = x + (r + 0.5) * _resolution + 1e-2;
          double temp_y = y + (s + 0.5) * _resolution + 1e-2;
          double temp_z = (t + 0.5) * _resolution + 1e-2;
          if ( (Eigen::Vector2d(temp_x,temp_y) - Eigen::Vector2d(x,y)).norm() <= radius )
          {
            pt_random.x = temp_x;
            pt_random.y = temp_y;
            pt_random.z = temp_z;
            cloudMap.points.push_back(pt_random);
          }
        }
      }
  }

  // generate circle obs
  for (int i = 0; i < circle_num_; ++i) {
    double x, y, z;
    x = rand_x(eng);
    y = rand_y(eng);
    z = rand_z_(eng);

    x = floor(x / _resolution) * _resolution + _resolution / 2.0;
    y = floor(y / _resolution) * _resolution + _resolution / 2.0;
    z = floor(z / _resolution) * _resolution + _resolution / 2.0;

    Eigen::Vector3d translate(x, y, z);

    double theta = rand_theta_(eng);
    Eigen::Matrix3d rotate;
    rotate << cos(theta), -sin(theta), 0.0, sin(theta), cos(theta), 0.0, 0, 0,
        1;

    double radius1 = rand_radius_(eng);
    double radius2 = rand_radius2_(eng);

    // draw a circle centered at (x,y,z)
    Eigen::Vector3d cpt;
    for (double angle = 0.0; angle < 6.282; angle += _resolution / 2) {
      cpt(0) = 0.0;
      cpt(1) = radius1 * cos(angle);
      cpt(2) = radius2 * sin(angle);

      // inflate
      Eigen::Vector3d cpt_if;
      for (int ifx = -0; ifx <= 0; ++ifx)
        for (int ify = -0; ify <= 0; ++ify)
          for (int ifz = -0; ifz <= 0; ++ifz) {
            cpt_if = cpt + Eigen::Vector3d(ifx * _resolution, ify * _resolution,
                                           ifz * _resolution);
            cpt_if = rotate * cpt_if + Eigen::Vector3d(x, y, z);
            pt_random.x = cpt_if(0);
            pt_random.y = cpt_if(1);
            pt_random.z = cpt_if(2);
            cloudMap.push_back(pt_random);
          }
    }
  }

  cloudMap.width = cloudMap.points.size();
  cloudMap.height = 1;
  cloudMap.is_dense = true;

  SNR_WARN("Finished generate random map ");
}

void pubSensedPoints() {
  pcl::toROSMsg(cloudMap, globalMap_pcd);
  globalMap_pcd.header.frame_id = "world";
  _all_map_pub.publish(globalMap_pcd);
}

int main(int argc, char** argv) {
  snr::init(argc, argv, "random_map_sensing");
  snr::Node n("~");

  // Latched, as the MuJoCo bridge sends its world: who subscribes for the
  // last one (the console) gets it from either simulator
  _all_map_pub = n.advertise<sensor_msgs::msg::PointCloud2>("/map_generator/global_cloud", 1, true);

  snr::param("init_state_x", _init_x, 0.0);
  snr::param("init_state_y", _init_y, 0.0);

  snr::param("map/x_size", _x_size, 50.0);
  snr::param("map/y_size", _y_size, 50.0);
  snr::param("map/z_size", _z_size, 5.0);
  snr::param("map/obs_num", _obs_num, 30);
  snr::param("map/resolution", _resolution, 0.1);
  snr::param("map/circle_num", circle_num_, 30);

  snr::param("ObstacleShape/lower_rad", _w_l, 0.3);
  snr::param("ObstacleShape/upper_rad", _w_h, 0.8);
  snr::param("ObstacleShape/lower_hei", _h_l, 3.0);
  snr::param("ObstacleShape/upper_hei", _h_h, 7.0);

  snr::param("ObstacleShape/radius_l", radius_l_, 7.0);
  snr::param("ObstacleShape/radius_h", radius_h_, 7.0);
  snr::param("ObstacleShape/z_l", z_l_, 7.0);
  snr::param("ObstacleShape/z_h", z_h_, 7.0);
  snr::param("ObstacleShape/theta", theta_, 7.0);

  snr::param("sensing/radius", _sensing_range, 10.0);
  snr::param("sensing/rate", _sense_rate, 10.0);

  snr::param("min_distance", _min_dist, 1.0);
  snr::param("start_clearance", _start_clearance, 1.5);
  int seed_param;
  snr::param("ObstacleShape/seed", seed_param, 0);  // 0: random map every run

  _x_l = -_x_size / 2.0;
  _x_h = +_x_size / 2.0;

  _y_l = -_y_size / 2.0;
  _y_h = +_y_size / 2.0;

  _obs_num = min(_obs_num, (int)_x_size * 10);
  _z_limit = _z_size;

  snr::sleep_clock(0.5);

  // A drawn seed fits an int, so the logged "seed=N" can be passed back as
  // map_seed:=N. Negative seeds are taken as their unsigned value, which
  // replays seeds logged before (above 2^31).
  unsigned int seed = seed_param != 0 ? static_cast<unsigned int>(seed_param) : (rd() & 0x7fffffffu);
  cout << "seed=" << seed << endl;
  eng.seed(seed);

  RandomMapGenerateCylinder();

  snr::Rate loop_rate(_sense_rate);

  while (snr::ok()) {
    pubSensedPoints();
    snr::spin_some();
    loop_rate.sleep();
  }
}