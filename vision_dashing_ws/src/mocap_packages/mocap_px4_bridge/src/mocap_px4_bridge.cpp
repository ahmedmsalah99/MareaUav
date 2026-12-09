#include <exception>
#include <stdexcept>
#include <chrono>
#include <memory>
#include <cmath>
#include <array>
#include <deque>

#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"

#include <px4_msgs/msg/vehicle_odometry.hpp>

#ifdef PX4_ROS_TIMESYNC
	#include <px4_msgs/msg/timesync.hpp>
#endif

#include <geometry_msgs/msg/pose_stamped.hpp>

using std::placeholders::_1;

using namespace std::chrono_literals;


class MocapPX4Bridge : public rclcpp::Node
{
public:
	MocapPX4Bridge() : Node("mocap_px4_bridge") {
		this->declare_parameter("mocap_topic", "/Robot_1/pose");
		this->declare_parameter("px4_topic", "/fmu/in/vehicle_visual_odometry");
		// NED z [m] of the drone centre when it sits on the ground (negative = above
		// the floor). 0 disables the correction. From config/params.yaml, no default.
		_center_z_ned = this->declare_parameter<double>("drone_center_z_ned_m");
		// World-frame velocity sent to PX4 (fused with EKF2_EV_CTRL bit 2): position change over the
		// last velocity_window_s [s] of samples, with variance velocity_std_mps^2.
		// Without it the EKF has to infer velocity from position + IMU only, and in the
		// mocap sim it was off by several cm/s while the position was right.
		_vel_window = this->declare_parameter<double>("velocity_window_s");
		const double vel_std = this->declare_parameter<double>("velocity_std_mps");
		_vel_var = static_cast<float>(vel_std * vel_std);

		const std::string mocap_topic = this->get_parameter("mocap_topic").as_string();
		const std::string px4_topic = this->get_parameter("px4_topic").as_string();

		RCLCPP_INFO(get_logger(), "mocap_topic: %s", mocap_topic.c_str());
		RCLCPP_INFO(get_logger(), "px4_topic: %s", px4_topic.c_str());

		poseSub = this->create_subscription<geometry_msgs::msg::PoseStamped>(mocap_topic, 10, std::bind(&MocapPX4Bridge::poseCallback, this, _1));
		odomPub = this->create_publisher<px4_msgs::msg::VehicleOdometry>(px4_topic, 10);
	}

private:
	void poseCallback(const geometry_msgs::msg::PoseStamped::UniquePtr);
	void fixingOdometry(px4_msgs::msg::VehicleOdometry &odom_data);
	void quaternionToEuler(std::array<float, 4> q);

	double _center_z_ned = 0.0;
	bool   _first_mocap = true;
	double _z_off = 0.0;
	double _euler_angles[3] = {0.0, 0.0, 0.0};

	struct Sample { double t; double p[3]; };
	std::deque<Sample> _hist;        // recent NED positions (drone centre) with sample time [s]
	double _vel_window = 0.1;
	float  _vel_var    = 0.0025f;
	void fillVelocity(px4_msgs::msg::VehicleOdometry &odom);

	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr poseSub;
	rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odomPub;
};

void MocapPX4Bridge::poseCallback(const geometry_msgs::msg::PoseStamped::UniquePtr poseMsg){
	RCLCPP_INFO_ONCE(get_logger(), "Recived first msg from optitrack.");
	RCLCPP_INFO_ONCE(get_logger(), "P: %f, %f, %f", poseMsg->pose.position.x,
					poseMsg->pose.position.y, poseMsg->pose.position.z);
	RCLCPP_INFO_ONCE(get_logger(), "q: %f, %f, %f, %f", poseMsg->pose.orientation.w,
					poseMsg->pose.orientation.x, poseMsg->pose.orientation.y, poseMsg->pose.orientation.z);
  const auto &p = poseMsg->pose.position;
  const auto &q = poseMsg->pose.orientation;
  const double q_norm = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q_norm) || q_norm <= 0.0)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Skipping invalid MoCap pose");
    return;
  }
	px4_msgs::msg::VehicleOdometry odomMsg;

	odomMsg.pose_frame = odomMsg.POSE_FRAME_FRD;
	odomMsg.timestamp = uint64_t(poseMsg->header.stamp.sec)*1000000 + uint64_t(poseMsg->header.stamp.nanosec)/1000;
	odomMsg.timestamp_sample = odomMsg.timestamp;

	//odomMsg.position[0] = poseMsg->pose.position.x;
	//odomMsg.position[1] = -poseMsg->pose.position.y;
	//odomMsg.position[2] = -poseMsg->pose.position.z;


        odomMsg.position[0] = -poseMsg->pose.position.z;
        odomMsg.position[1] = -poseMsg->pose.position.x;
        odomMsg.position[2] = poseMsg->pose.position.y;

	//odomMsg.q[0] = poseMsg->pose.orientation.w;
	//odomMsg.q[1] = poseMsg->pose.orientation.x;
	//odomMsg.q[2] = - poseMsg->pose.orientation.y;
	//odomMsg.q[3] = - poseMsg->pose.orientation.z;

	// rotation quaternion
        /*double r0 = 0.5;
        double r1 = 0.5;
        double r2 = -0.5;
        double r3 = -0.5;

	double q0 = poseMsg->pose.orientation.w;
	double q1 = poseMsg->pose.orientation.x;
	double q2 = poseMsg->pose.orientation.y;
	double q3 = poseMsg->pose.orientation.z;

	odomMsg.q[0] = r0*q0 - r1*q1 - r2*q2 - r3*q3;
	odomMsg.q[1] = r0*q1 + r1*q0 - r2*q3 + r3*q2;
	odomMsg.q[2] = r0*q2 + r1*q3 + r2*q0 - r3*q1;
	odomMsg.q[3] = r0*q3 - r1*q2 + r2*q1 + r3*q0;*/

	odomMsg.q[0] = poseMsg->pose.orientation.w;
        odomMsg.q[1] = -poseMsg->pose.orientation.z;
        odomMsg.q[2] = -poseMsg->pose.orientation.x;
        odomMsg.q[3] = poseMsg->pose.orientation.y;

	// Move the rigid-body point to the drone centre (lab StatesHandler::fixingOdometry).
	quaternionToEuler(odomMsg.q);
	fixingOdometry(odomMsg);
	fillVelocity(odomMsg);

	odomPub -> publish(odomMsg);
	RCLCPP_INFO_ONCE(get_logger(), "Sent to PX4 as:");
	RCLCPP_INFO_ONCE(get_logger(), "P: %f, %f, %f", odomMsg.position[0],
					odomMsg.position[1], odomMsg.position[2]);
	RCLCPP_INFO_ONCE(get_logger(), "q: %f, %f, %f, %f", odomMsg.q[0],
					odomMsg.q[1], odomMsg.q[2], odomMsg.q[3]);
}


// %%%--------------------------%%%
// --------- VELOCITY FROM POSES ----------

// World-frame velocity of the drone centre: (newest - oldest) / dt over the samples of the
// last _vel_window seconds (a difference over several samples, so the jitter of a
// single 8 ms step at 120 Hz is not amplified). Until the window holds a span of at
// least half its length, the velocity is sent as NaN (= not available).
void MocapPX4Bridge::fillVelocity(px4_msgs::msg::VehicleOdometry &odom)
{
	const double t = odom.timestamp_sample * 1e-6;
	if (!_hist.empty() && (t <= _hist.back().t || t - _hist.back().t > 0.5))
		_hist.clear();                                   // time went back or a long gap: restart
	_hist.push_back({t, {odom.position[0], odom.position[1], odom.position[2]}});
	while (_hist.size() > 2 && t - _hist[1].t >= _vel_window) _hist.pop_front();

	// Same world frame as the position (pose_frame FRD: world-fixed, mocap heading).
	odom.velocity_frame = odom.VELOCITY_FRAME_FRD;
	const double dt = t - _hist.front().t;
	if (dt >= 0.5 * _vel_window) {
		for (int i = 0; i < 3; ++i) {
			odom.velocity[i] = static_cast<float>((_hist.back().p[i] - _hist.front().p[i]) / dt);
			odom.velocity_variance[i] = _vel_var;
		}
	} else {
		for (int i = 0; i < 3; ++i) {
			odom.velocity[i] = NAN;
			odom.velocity_variance[i] = NAN;
		}
	}
}


// %%%--------------------------%%%
// --------- FIXING ODOMETRY ----------

// The mocap rigid-body point is not the drone centre. At the first mocap sample
// (drone on the ground) the vertical offset between them is measured, then the
// offset, rotated by the attitude, is removed from every position sent to PX4.
void MocapPX4Bridge::fixingOdometry(px4_msgs::msg::VehicleOdometry &odom_data)
{
	if(_first_mocap && _center_z_ned != 0.0)
	{
		_z_off = (odom_data.position[2] - _center_z_ned);
		RCLCPP_INFO(get_logger(), "drone centre offset: rigid body z %.3f, centre z %.3f -> offset %.3f m",
		            odom_data.position[2], _center_z_ned, _z_off);

		_first_mocap = false;
	}

	// adjusting the altitude to get the centre.
	Eigen::Matrix3d R = Eigen::Matrix3d();
	Eigen::Vector3d offset = Eigen::Vector3d();
	Eigen::Vector3d rotated_offset = Eigen::Vector3d();

	offset << 0, 0, _z_off;

	double phi = _euler_angles[0];
	double theta = _euler_angles[1];
	double psi = _euler_angles[2];

	// building the Rotation matrix from body frame to inertial frame
	R << cos(psi)*cos(theta), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), sin(phi)*sin(psi)+cos(phi)*sin(theta)*cos(psi),
	    cos(theta)*sin(psi), cos(phi)*cos(psi)+sin(phi)*sin(theta)*sin(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi),
	    -sin(theta), sin(phi)*cos(theta), cos(phi)*cos(theta);

	rotated_offset = R*offset;

	odom_data.position[0] -= rotated_offset(0);
	odom_data.position[1] -= rotated_offset(1);
	odom_data.position[2] -= rotated_offset(2);
}


// %%%--------------------------%%%
// --------- EULER ANGLES FROM QUATERNIONS ----------

void MocapPX4Bridge::quaternionToEuler(std::array<float, 4> q)
{
	double euler_angles[3];
	// roll (x-axis rotation)
	double sinr_cosp = 2 * (q[0] * q[1] + q[2] * q[3]);
	double cosr_cosp = 1 - 2 * (q[1] * q[1] + q[2] * q[2]);
	euler_angles[0] = atan2(sinr_cosp, cosr_cosp);

	// pitch (y-axis rotation)
	double sinp = 2 * (q[0] * q[2] - q[3] * q[1]);
	if (std::abs(sinp) >= 1)
		euler_angles[1] = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
	else
		euler_angles[1] = std::asin(sinp);

	// yaw (z-axis rotation)
	double siny_cosp = 2 * (q[0] * q[3] + q[1] * q[2]);
	double cosy_cosp = 1 - 2 * (q[2] * q[2] + q[3] * q[3]);
	euler_angles[2] = atan2(siny_cosp, cosy_cosp);

	if(euler_angles[2] < 0.0)
		euler_angles[2] += 2*M_PI;

	_euler_angles[0] = euler_angles[0];
	_euler_angles[1] = euler_angles[1];
	_euler_angles[2] = euler_angles[2];
}


int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
  int result = 0;
  try
  {
	rclcpp::spin(std::make_shared<MocapPX4Bridge>());

  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("mocap_px4_bridge"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
