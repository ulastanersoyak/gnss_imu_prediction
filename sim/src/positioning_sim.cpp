// A ROS 2 node between Cosys-AirSim (its airsim_ros_pkgs node) and the
// position estimator (localization_core airsim/):
//
//   /airsim_node/drone/imu/imu     (sensor_msgs/Imu)       -> imu_sample -> add_imu_sample
//   /airsim_node/drone/gps/gps     (sensor_msgs/NavSatFix) -> gps_fix    -> add_gps_fix
//   /airsim_node/drone/odom_local  (nav_msgs/Odometry)     -> velocity for
//                                  the GPS fix
//   /positioning/estimate, /prediction, /baseline, /gps (geometry_msgs/
//     PoseStamped, frame enu)  -> rosbag2, evaluate.py, rviz2 (sim/rviz/)
//
// The drone is flown by localization_core's airsim/autopilot.py (a figure
// eight over /cmd_vel), started by the launch file; this program only
// measures and estimates.
//
// Frames come from tf2 (localization_core sim/src/ros_sim.hpp): AirSim's
// north-west-up world is turned into enu with the static transform
// airsim.launch.py publishes. AirSim stamps run on its own clock, behind
// the wall clock; the estimator gets seconds since the first message, the
// published estimates keep the original stamps so they line up with the
// truth (TF enu -> drone). The callbacks run one at a time on rclcpp's
// single threaded executor, so the estimator needs no locks.
//
// After every IMU sample the filter predicts where the drone will be
// `horizon` seconds later. That prediction is published stamped with the
// time it is for (rviz2 shows it as the "ghost"), so evaluate.py can
// compare it with the truth at that time. The baseline is the last raw fix
// extrapolated with its velocity, the same horizon ahead.
//
// Options are ROS parameters, defined in positioning_sim_parameters.yaml
// (generate_parameter_library; `ros2 param describe /positioning_sim
// <name>`); sim/run.sh turns --name value into name:=value.

#include "imu_errors.hpp"
#include "ros_sim.hpp"

#include <gnss_imu_prediction/positioning_sim_parameters.hpp>

#include "kalman/position_estimator.hpp"
#include "kalman/measurements.hpp"

#include <GeographicLib/LocalCartesian.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <Eigen/Geometry>

#include <deque>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <optional>
#include <random>
#include <string>

namespace
{
constexpr double pi = std::numbers::pi;
constexpr double deg = pi / 180;
// AirSim's gravity (msr::airlib::EarthUtils, SimpleFlight).
constexpr double world_gravity = 9.8;

using vec3 = Eigen::Vector3d;
using parameters = positioning_sim_parameters::Params;

class positioning_sim
{
  // A prediction whose time has not come yet: checked against the truth then.
  struct prediction
  {
    rclcpp::Time target; // on AirSim's clock
    double target_t;     // the same in seconds since the first message
    vec3 position;
  };

  rclcpp::Node::SharedPtr node_;
  parameters opt_;
  ros_sim::frames frames_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr estimate_pub_{};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr prediction_pub_{};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr baseline_pub_{};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gps_pub_{};
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_{};
  std::optional<double> t0_{};
  vec3 velocity_enu_{ vec3::Zero () }; // the latest true velocity
  std::int64_t last_gps_stamp_{ -1 };
  GeographicLib::LocalCartesian frame_;
  position_estimator estimator_;

  std::mt19937 rng_;
  std::normal_distribution<double> unit_noise_{ 0.0, 1.0 };
  vec3 gps_drift_{ vec3::Zero () };
  double last_gps_t_{ -1 };

  // Separate generators for the altitude and the IMU errors, so that
  // changing one error leaves the others' noise as it was.
  std::mt19937 error_rng_;
  std::normal_distribution<double> error_noise_{ 0.0, 1.0 };
  ros_sim::imu_errors imu_errors_;

  struct raw_fix
  {
    rclcpp::Time stamp;
    vec3 position;
    vec3 velocity;
  };
  std::optional<raw_fix> last_raw_fix_{};
  std::deque<prediction> pending_{};
  std::size_t gps_fixes_{ 0 };
  std::size_t gps_rejected_{ 0 };
  std::optional<double> last_error_{};

  double sim_t_{ 0 };
  double last_print_t_{ 0 };

public:
  explicit positioning_sim (const rclcpp::Node::SharedPtr &node)
      : node_ (node),
        opt_ (positioning_sim_parameters::ParamListener (node).get_params ()),
        frames_ (*node),
        frame_ (opt_.origin_latitude, opt_.origin_longitude, opt_.origin_altitude),
        estimator_ (make_estimator_config (opt_)),
        rng_ (static_cast<unsigned> (opt_.seed)),
        error_rng_ (static_cast<unsigned> (opt_.seed + 1)),
        imu_errors_ (opt_.accel_bias, opt_.tilt_error * deg, opt_.heading_error * deg,
                     opt_.orientation_error_tau, static_cast<unsigned> (opt_.seed + 2))
  {
  }

  static estimator_config
  make_estimator_config (const parameters &opt)
  {
    estimator_config config{};
    config.gravity_mps2 = world_gravity;
    config.gps_vertical_factor = opt.gps_vfactor;
    return config;
  }

  void
  start ()
  {
    using geometry_msgs::msg::PoseStamped;
    estimate_pub_ = node_->create_publisher<PoseStamped> ("/positioning/estimate", 100);
    prediction_pub_ = node_->create_publisher<PoseStamped> ("/positioning/prediction", 100);
    baseline_pub_ = node_->create_publisher<PoseStamped> ("/positioning/baseline", 100);
    gps_pub_ = node_->create_publisher<PoseStamped> ("/positioning/gps", 10);
    const std::string prefix = "/airsim_node/drone/";
    subscriptions_.push_back (node_->create_subscription<sensor_msgs::msg::Imu> (
        prefix + "imu/imu", 100, [this] (const sensor_msgs::msg::Imu &m) { on_imu (m); }));
    subscriptions_.push_back (node_->create_subscription<sensor_msgs::msg::NavSatFix> (
        prefix + "gps/gps", 10, [this] (const sensor_msgs::msg::NavSatFix &m) { on_gps (m); }));
    subscriptions_.push_back (node_->create_subscription<nav_msgs::msg::Odometry> (
        prefix + "odom_local", 100, [this] (const nav_msgs::msg::Odometry &m) { on_odom (m); }));
    std::cout << "waiting for AirSim's ROS 2 node (/airsim_node/drone/...)" << std::endl;
  }

  void
  print_summary () const
  {
    std::cout << "done after " << std::fixed << std::setprecision (1) << sim_t_
              << " s; gps fixes " << gps_fixes_ << ", rejected by the filter " << gps_rejected_
              << std::endl;
  }

private:
  // Seconds since the first message (AirSim stamps run on its own clock).
  // Also moves the simulation time on: the status line every second, the
  // end after `duration`.
  double
  sim_time (const rclcpp::Time &stamp)
  {
    if (!t0_)
      {
        t0_ = stamp.seconds ();
        std::cout << "connected, predicting " << opt_.horizon << " s ahead" << std::endl;
      }
    const double t = stamp.seconds () - *t0_;
    sim_t_ = std::max (sim_t_, t);
    if (sim_t_ - last_print_t_ >= 1.0)
      {
        last_print_t_ = sim_t_;
        print_status ();
      }
    if (opt_.duration > 0 && sim_t_ >= opt_.duration)
      {
        rclcpp::shutdown ();
      }
    return t;
  }

  void
  on_imu (const sensor_msgs::msg::Imu &msg)
  {
    // The orientation is body -> AirSim's world (msg frame "drone": the
    // node reports it against world); enu <- body = (enu <- world) * that.
    const auto world = frames_.fixed ("world");
    if (!world)
      {
        return; // the static transforms are not there yet
      }
    const rclcpp::Time stamp (msg.header.stamp);
    const double t = sim_time (stamp);
    Eigen::Quaterniond q;
    tf2::fromMsg (msg.orientation, q);
    q = Eigen::Quaterniond (world->rotation ()) * q;
    imu_sample sample{};
    sample.time_s = t;
    sample.orientation = q;
    // Specific force is in the body frame (forward, left, up), the frame the
    // estimator expects.
    const auto &a = msg.linear_acceleration;
    sample.specific_force = { a.x, a.y, a.z };
    on_imu_sample (stamp, sample);
  }

  void
  on_gps (const sensor_msgs::msg::NavSatFix &msg)
  {
    // The node republishes the latest GPS output at its own rate; a new fix
    // has a new stamp (the receiver's update time, 1 Hz in the settings).
    const rclcpp::Time stamp (msg.header.stamp);
    if (stamp.nanoseconds () == last_gps_stamp_)
      return;
    last_gps_stamp_ = stamp.nanoseconds ();
    on_fix (sim_time (stamp), stamp, msg.latitude, msg.longitude, msg.altitude);
  }

  void
  on_odom (const nav_msgs::msg::Odometry &msg)
  {
    // AirSim's linear velocity is in its world axes, which tf2 places in
    // enu (the odometry frame does not turn against the world).
    const auto odom = frames_.fixed (msg.header.frame_id);
    if (!odom)
      {
        return;
      }
    vec3 v;
    tf2::fromMsg (msg.twist.twist.linear, v);
    (void)sim_time (rclcpp::Time (msg.header.stamp));
    velocity_enu_ = odom->rotation () * v;
    check_predictions ();
  }

  [[nodiscard]] vec3
  to_local (double lat, double lon, double altitude) const
  {
    vec3 p;
    frame_.Forward (lat, lon, altitude, p.x (), p.y (), p.z ());
    return p;
  }

  [[nodiscard]] vec3
  to_local (const utm &position, double altitude) const
  {
    const auto [lat, lon] = position.to_latlon ();
    return to_local (lat, lon, altitude);
  }

  void
  on_imu_sample (const rclcpp::Time &stamp, const imu_sample &sample)
  {
    if (!estimator_.add_imu_sample (imu_errors_.apply (sample)))
      {
        return;
      }

    const auto now = estimator_.estimate ();
    const auto ahead = estimator_.predict_ahead (opt_.horizon);
    if (!now || !ahead)
      {
        return;
      }
    const vec3 now_local = to_local (now->position, now->altitude_m);
    const vec3 ahead_local = to_local (ahead->position, ahead->altitude_m);
    const rclcpp::Time target = stamp + rclcpp::Duration::from_seconds (opt_.horizon);

    // Pointing along the estimated velocity (the arrows in rviz2).
    const auto heading = ros_sim::heading_of ({ now->velocity_east_mps, now->velocity_north_mps, 0 });
    estimate_pub_->publish (ros_sim::pose_msg (stamp, now_local, heading));
    prediction_pub_->publish (ros_sim::pose_msg (target, ahead_local, heading));
    if (last_raw_fix_)
      {
        const double dt = (target - last_raw_fix_->stamp).seconds ();
        baseline_pub_->publish (ros_sim::pose_msg (
            target, last_raw_fix_->position + (last_raw_fix_->velocity * dt),
            ros_sim::heading_of (last_raw_fix_->velocity)));
      }
    pending_.push_back ({ target, sample.time_s + opt_.horizon, ahead_local });
  }

  // A fix from AirSim's receiver, with the receiver errors added. Its
  // velocity output comes from the odometry.
  void
  on_fix (double t, const rclcpp::Time &stamp, double lat, double lon, double alt)
  {
    const double dt = last_gps_t_ < 0 ? 0 : t - last_gps_t_;
    last_gps_t_ = t;

    // Receiver model: white noise plus an optional slowly wandering
    // (first order Gauss-Markov) error.
    if (opt_.gps_drift > 0 && dt > 0)
      {
        const double phi = std::exp (-dt / opt_.gps_drift_tau);
        const double s = opt_.gps_drift * std::sqrt (1 - phi * phi);
        gps_drift_.x () = phi * gps_drift_.x () + s * unit_noise_ (rng_);
        gps_drift_.y () = phi * gps_drift_.y () + s * unit_noise_ (rng_);
        gps_drift_.z () = phi * gps_drift_.z ()
                          + opt_.gps_vfactor * s * error_noise_ (error_rng_);
      }
    const double noise_up
        = gps_drift_.z ()
          + opt_.gps_vfactor * opt_.gps_noise * error_noise_ (error_rng_);
    const double noise_e = gps_drift_.x () + opt_.gps_noise * unit_noise_ (rng_);
    const double noise_n = gps_drift_.y () + opt_.gps_noise * unit_noise_ (rng_);
    const double v_east = velocity_enu_.x () + opt_.speed_noise * unit_noise_ (rng_);
    const double v_north = velocity_enu_.y () + opt_.speed_noise * unit_noise_ (rng_);
    // Only the raw baseline gets a climb rate: NMEA has no vertical velocity,
    // so the filter never sees this.
    const double v_up = velocity_enu_.z () + opt_.speed_noise * error_noise_ (error_rng_);
    const double speed = std::hypot (v_east, v_north);

    gps_fix fix{};
    fix.time_s = t;
    try
      {
        fix.position = utm (lat, lon);
      }
    catch (const std::exception &ex)
      {
        std::cerr << "navsat: " << ex.what () << "\n";
        return;
      }
    fix.position.update_easting (noise_e);
    fix.position.update_northing (noise_n);
    fix.altitude_m = alt + noise_up;
    fix.speed_mps = speed;
    if (speed >= 0.3) // receivers leave the course empty when slow
      {
        double course = std::atan2 (v_east, v_north) * 180 / pi;
        fix.course_deg = course < 0 ? course + 360 : course;
      }
    fix.hdop = std::max (opt_.gps_noise, 0.5) / 2.0; // sigma = hdop * 2 m

    const vec3 raw = to_local (fix.position, *fix.altitude_m);
    last_raw_fix_ = raw_fix{ stamp, raw, { v_east, v_north, v_up } };
    gps_pub_->publish (ros_sim::pose_msg (stamp, raw, ros_sim::heading_of ({ v_east, v_north, 0 })));

    ++gps_fixes_;
    const auto result = estimator_.add_gps_fix (fix);
    if (result == position_estimator::fix_result::rejected
        || result == position_estimator::fix_result::reset)
      {
        ++gps_rejected_;
      }
  }

  // Compares the latest prediction whose time has come with where the drone
  // really was then (tf2 interpolates the truth). Only for the status line:
  // evaluate.py scores the recording.
  void
  check_predictions ()
  {
    std::optional<double> latest;
    while (!pending_.empty ())
      {
        const auto truth = frames_.lookup ("drone", pending_.front ().target);
        if (!truth)
          {
            // Not there yet, or already too old for tf2's buffer. (AirSim's
            // clock is not the wall clock: compare with the simulation's.)
            if (sim_t_ - pending_.front ().target_t > 5.0)
              {
                pending_.pop_front ();
                continue;
              }
            break;
          }
        latest = (pending_.front ().position - truth->translation ()).norm ();
        pending_.pop_front ();
      }
    if (latest)
      {
        last_error_ = latest;
      }
  }

  void
  print_status () const
  {
    std::cout << std::fixed << std::setprecision (2) << "t=" << std::setw (6) << sim_t_
              << "s | ghost +" << opt_.horizon << "s, latest 3D error "
              << (last_error_ ? std::to_string (*last_error_) : std::string ("-"))
              << " m | gps fixes " << gps_fixes_ << " (rejected " << gps_rejected_ << ")"
              << std::endl;
  }
};
} // namespace

int
main (int argc, char *argv[])
{
  rclcpp::init (argc, argv);
  try
    {
      const auto node = rclcpp::Node::make_shared ("positioning_sim");
      positioning_sim sim (node);
      sim.start ();
      rclcpp::spin (node); // until Ctrl-C or `duration`
      sim.print_summary ();
    }
  catch (const std::exception &e)
    {
      std::cerr << "positioning_sim: " << e.what () << "\n";
      rclcpp::shutdown ();
      return 2;
    }
  return 0;
}
