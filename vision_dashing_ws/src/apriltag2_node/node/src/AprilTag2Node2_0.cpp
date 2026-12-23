#include <AprilTag2Node.hpp>
#include <class_loader/register_macro.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <iostream>
#include <fstream>
// default tag families
#include <tag16h5.h>
#include <tag25h9.h>
#include <tag36h11.h>
#include <math.h>
#include <cmath>
#include <Eigen/Dense>
#include <cstdlib>
#include <cstring>

std::ofstream detectionLog;

AprilTag2Node::AprilTag2Node() : Node("apriltag2", rclcpp::NodeOptions().use_intra_process_comms(true))
{
	// Image input, chosen by the image_transport parameter (set in every cfg yaml):
	//   raw        -> sensor_msgs/Image on apriltag/image (mono8 from v4l2_camera on the Pi:
	//                 no JPEG encode/decode, which cost ~300-400 ms per frame on a Pi 3)
	//   compressed -> sensor_msgs/CompressedImage on apriltag/image/compressed/compressed (sim)
	// Depth 1, best effort: always process the NEWEST frame. With the default
	// sensor-data depth (5) frames queued up while a slow detection ran, and the
	// estimate fell more than a second behind the camera.
	const auto image_transport = declare_parameter<std::string>("image_transport");
	const auto img_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
	if (image_transport == "raw") {
		sub_img_raw = this->create_subscription<sensor_msgs::msg::Image>("apriltag/image", img_qos,
			std::bind(&AprilTag2Node::onRawImage, this, std::placeholders::_1));
	} else if (image_transport == "compressed") {
		sub_img = this->create_subscription<sensor_msgs::msg::CompressedImage>("apriltag/image/compressed/compressed", img_qos,
			std::bind(&AprilTag2Node::onImage, this, std::placeholders::_1));
	} else {
		throw std::runtime_error("image_transport must be 'raw' or 'compressed', got '" + image_transport + "'");
	}
	RCLCPP_INFO(get_logger(), "image input: %s", image_transport.c_str());
	rmw_qos_profile_t tf_qos_profile = rmw_qos_profile_default;
	tf_qos_profile.depth = 1;


	odometry_sub = this->create_subscription<px4_msgs::msg::VehicleOdometry>("fmu/out/vehicle_odometry",
		rclcpp::QoS(rclcpp::QoSInitialization(rmw_qos_profile_sensor_data.history,rmw_qos_profile_sensor_data.depth),rmw_qos_profile_sensor_data),
		std::bind(&AprilTag2Node::getDroneOdometry, this, std::placeholders::_1));
	pub_platformCenter = this->create_publisher<geometry_msgs::msg::TransformStamped>("platform_center",1);
	pub_platformCenter_gt = this->create_publisher<geometry_msgs::msg::TransformStamped>("platform_center_gt",1);
	pub_n_tags = this->create_publisher<std_msgs::msg::Int32>("platform_center/n_tags", 10);

	declare_parameter<std::string>("family", "36h11");
	declare_parameter<double>("size", 2.0);
	declare_parameter<int>("max_hamming", 0);
	declare_parameter<bool>("z_up", false);
	get_parameter("family", tag_family);
	get_parameter("size", tag_edge_size);
	get_parameter("max_hamming", max_hamming);
	get_parameter("z_up", z_up);


	// Per-mode parameters (cfg/apriltag_<sim|mocap|hw>.yaml). No in-code
	// defaults: a missing value stops the node at startup.
	loadCameraAndPadParams();


	if(!tag_create.count(tag_family)) {
		throw std::runtime_error("unsupported tag family: " + tag_family);
	}
	_tagFamily = tag_create.at(tag_family)();
	_tagDetector = apriltag_detector_create();

	declare_parameter<float>("decimate", 1.0);
	declare_parameter<float>("blur", 0.0);
	declare_parameter<int>("threads", 1);
	declare_parameter<int>("debug", 0);
	declare_parameter<int>("refine", 1);
	declare_parameter<double>("x_err_thld", 100.0);
	declare_parameter<double>("y_err_thld", 100.0);
	declare_parameter<double>("z_err_thld", 100.0);
	declare_parameter<double>("iter_err_thld", 10.0);

	get_parameter("decimate", _tagDetector->quad_decimate);
	get_parameter("blur", _tagDetector->quad_sigma);
	get_parameter("threads", _tagDetector->nthreads);
	get_parameter("debug", _tagDetector->debug);
	get_parameter("refine-edges", _tagDetector->refine_edges);
	get_parameter("x_err_thld", _x_err_thld);
	get_parameter("y_err_thld", _y_err_thld);
	get_parameter("z_err_thld", _z_err_thld);
	get_parameter("iter_err_thld", _iter_err_thld);

	apriltag_detector_add_family(_tagDetector, _tagFamily);


	detectionLog.open("matlab_data_sim.txt");
	detectionLog << "det_tags,horiz_dist,vert_dist,timestamp\n";

}

AprilTag2Node::~AprilTag2Node()
{
	apriltag_detector_destroy(_tagDetector);
	tag_destroy.at(tag_family)(_tagFamily);
	detectionLog.close();
}

void AprilTag2Node::onImage(const sensor_msgs::msg::CompressedImage::SharedPtr msg_img)
{
	const rclcpp::Time t_arrive = this->now();
	// decode image
	image_u8_t* im = nullptr;

	if(msg_img->format=="rgb8; jpeg compressed bgr8") {
		// convert jpeg data
		int err = 0;
		pjpeg_t *pj = pjpeg_create_from_buffer(msg_img->data.data(), msg_img->data.size(), 0, &err);
		if (pj == nullptr) {
			RCLCPP_ERROR(get_logger(), "pjpeg error");
			return;
		}

		im = pjpeg_to_u8_baseline(pj);

		pjpeg_destroy(pj);
	} else {
		RCLCPP_ERROR(get_logger(), "not supported: %s",  msg_img->format.c_str());
		return;
	}

	if (im == nullptr) {
		RCLCPP_ERROR(get_logger(), "could not load image");
		return;
	}

	detectAndPublish(im, msg_img->header, t_arrive);
}

void AprilTag2Node::onRawImage(const sensor_msgs::msg::Image::SharedPtr msg_img)
{
	const rclcpp::Time t_arrive = this->now();
	const int w = static_cast<int>(msg_img->width), h = static_cast<int>(msg_img->height);
	const std::string& enc = msg_img->encoding;
	const bool mono = (enc == "mono8" || enc == "8UC1");
	const bool rgb = (enc == "rgb8"), bgr = (enc == "bgr8");
	if (!mono && !rgb && !bgr) {
		RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "raw image encoding not supported: %s (use mono8)", enc.c_str());
		return;
	}
	if (w <= 0 || h <= 0 || msg_img->data.size() < static_cast<size_t>(msg_img->step) * h) {
		RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "raw image has inconsistent size");
		return;
	}
	image_u8_t* im = image_u8_create(w, h);
	if (im == nullptr) {
		RCLCPP_ERROR(get_logger(), "could not allocate image");
		return;
	}
	for (int y = 0; y < h; ++y) {
		const uint8_t* src = msg_img->data.data() + static_cast<size_t>(y) * msg_img->step;
		uint8_t* dst = im->buf + static_cast<size_t>(y) * im->stride;
		if (mono) {
			std::memcpy(dst, src, w);
		} else {
			for (int x = 0; x < w; ++x) {
				const uint8_t* px = src + 3 * x;
				const int r = rgb ? px[0] : px[2], g = px[1], b = rgb ? px[2] : px[0];
				dst[x] = static_cast<uint8_t>((77 * r + 150 * g + 29 * b) >> 8);
			}
		}
	}
	detectAndPublish(im, msg_img->header, t_arrive);
}

void AprilTag2Node::detectAndPublish(image_u8_t* im, const std_msgs::msg::Header& header, const rclcpp::Time& t_arrive)
{
	const rclcpp::Time t_decoded = this->now();
	zarray_t* detections = apriltag_detector_detect(_tagDetector, im);
	const rclcpp::Time t_detected = this->now();
	// Where the vision delay goes (about once a second): image age when it reached
	// this node (camera + transport), image decode/convert, tag detection.
	RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
		"[timing] image age on arrival %.0f ms | decode %.0f ms | detection %.0f ms | tags %d",
		(t_arrive - rclcpp::Time(header.stamp)).seconds() * 1e3, (t_decoded - t_arrive).seconds() * 1e3,
		(t_detected - t_decoded).seconds() * 1e3, zarray_size(detections));

	// If no tags visible this frame, the drone has lost the platform. Clear the
	// stored tvec history so that when tags reappear the IPPE disambiguation
	// starts fresh rather than picking a solution relative to a stale position.
	if (zarray_size(detections) == 0) {
		_prev_tvec_.clear();
	}

	apriltag_msgs::msg::AprilTagDetectionArray msg_detections;
	msg_detections.header = header;

	tf2_msgs::msg::TFMessage tfs;

	for (int i = 0; i < zarray_size(detections); i++)
	{
		apriltag_detection_t *det;
		zarray_get(detections, i, &det);
		// RCLCPP_INFO(get_logger(), "[det] id=%d size=%.3f margin=%.1f", det->id, platform_tags.count(det->id) ? platform_tags[det->id] : -1.0, det->decision_margin);


		// ignore untracked tags
		if (tracked_tags.size() > 0 && !tracked_tags.count(det->id)) { continue; }

		// reject detections with more corrected bits than allowed
		if (det->hamming>max_hamming) { continue; }

		// detection
		apriltag_msgs::msg::AprilTagDetection msg_detection;
		msg_detection.family = std::string(det->family->name);
		msg_detection.id = det->id;
		msg_detection.hamming = det->hamming;
		msg_detection.decision_margin = det->decision_margin;
		msg_detection.centre.x = det->c[0];
		msg_detection.centre.y = det->c[1];
		std::memcpy(msg_detection.corners.data(), det->p, sizeof(double) * 8);
		std::memcpy(msg_detection.homography.data(), det->H->data, sizeof(double) * 9);
		

		// 3D orientation and position
		geometry_msgs::msg::TransformStamped tagTransform;
		tagTransform.header = header;
		// set child frame name by generic tag name or configured tag name
		tagTransform.child_frame_id = tracked_tags.size() ? tracked_tags.at(det->id) : std::string(det->family->name) + ":" + std::to_string(det->id);

		//This function computes the relative translation and rotation of each tag in the scene w.r.t the camera.
		//Then, it projects this information in the centre of the platform (related to the tag in the centre).
		// ignore tags that are not part of the configured pad layout
		if (!_tagToRef.count(det->id)) { continue; }

		try{
			tagTransform.transform = pnp(det, intrinsics, platform_tags[det->id], det->id);
		}catch (const cv::Exception& e) {
			continue;
		}
		if(std::isnan(tagTransform.transform.translation.x) || std::isnan(tagTransform.transform.translation.y) || std::isnan(tagTransform.transform.translation.z)) continue;
		if(std::abs(tagTransform.transform.translation.x) > 20 || std::abs(tagTransform.transform.translation.y) > 20 || std::abs(tagTransform.transform.translation.z) > 10) continue;
		msg_detections.detections.push_back(msg_detection);
		tfs.transforms.push_back(tagTransform);

		// Publish this tag's own estimate of the PAD POSITION, in isolation, in
		// the exact same final frame/convention as /platform_center — so it's
		// directly comparable to it and to the other tags' topics. tagTransform
		// itself is only "tag projected to the TAG5/platform reference + drone
		// body frame" (pnp() already applies TAGx_T_TAG5 and robot_T_cam) — the
		// combined /platform_center output additionally rotates that into the
		// world-aligned/NED frame (correctToPlatformFrame()), so we apply that
		// same final step here too. Deliberately NOT anomaly-clamped (unlike the
		// combined output) — clamping would hide exactly the jump we're trying
		// to see when diagnosing a mis-calibrated tag.
		auto pub_it = pub_platformCenter_per_tag.find(det->id);
		if (pub_it == pub_platformCenter_per_tag.end()) {
			pub_it = pub_platformCenter_per_tag.emplace(
				det->id,
				this->create_publisher<geometry_msgs::msg::TransformStamped>(
					"platform_center/tag_" + std::to_string(det->id), 1)
			).first;
		}
		geometry_msgs::msg::TransformStamped tagPlatformEstimate = tagTransform;
		correctToPlatformFrame3D(tagTransform.transform.translation.x, tagTransform.transform.translation.y,
		                         tagTransform.transform.translation.z,
		                         tagPlatformEstimate.transform.translation.x, tagPlatformEstimate.transform.translation.y,
		                         tagPlatformEstimate.transform.translation.z);
		pub_it->second->publish(tagPlatformEstimate);

	}
	if(zarray_size(detections) > 0 && msg_detections.detections.size() > 0) {
		publish_data_center( msg_detections,tfs );
	}

	// Number of pad tags used for the estimate in this frame (0 = pad not seen).
	std_msgs::msg::Int32 n_tags_msg;
	n_tags_msg.data = static_cast<int>(msg_detections.detections.size());
	pub_n_tags->publish(n_tags_msg);


	apriltag_detections_destroy(detections);

	image_u8_destroy(im);
}


void AprilTag2Node::correctToPlatformFrame(double x_in, double y_in, double &x_out, double &y_out) const
{
	// preparing for last rotation: the computed position is wrt drone frame: the
	// whole should be rotated in global frame. The rotation sign depends on the
	// chosen direction of z as well.
	int sign = z_up ? -1 : 1;
	double rotation_yaw = sign * _drone_yaw;

	// performing a scalar product with a rotation matrix on drone's z-axis: this
	// one rotates the error in the world frame, so it corresponds to real
	// working environment.
	double tx = cosf(rotation_yaw) * x_in - sinf(rotation_yaw) * y_in;
	double ty = sinf(rotation_yaw) * x_in + cosf(rotation_yaw) * y_in;

	// finally, adapting it to NED framework (rotations along Z by 90 degrees
	// counterclockwise and X by 180 degrees for z_up; rotation along Z by 180
	// degrees for z_down) — due to the sign of rotation angle.
	if (z_up) {
		x_out = -ty;
		y_out = tx;
	} else {
		x_out = -tx;
		y_out = -ty;
	}
}

void AprilTag2Node::correctToPlatformFrame3D(double x_in, double y_in, double z_in,
                                            double &x_out, double &y_out, double &z_out) const
{
	if (!z_up) {
		// Legacy z-down convention: yaw only, as before.
		correctToPlatformFrame(x_in, y_in, x_out, y_out);
		z_out = z_in;
		return;
	}
	// The body frame here (after robot_T_cam) is FLU: x forward, y left, z up.
	// PX4 gives R (FRD body -> NED). With S = diag(1,-1,-1), S*R*S maps FLU body
	// -> NWU world (x north, y west, z up). For a level drone this is the same
	// rotation by -yaw that correctToPlatformFrame() applies; with roll/pitch it
	// also removes the camera tilt (otherwise the pad shifts by about h*tan(tilt):
	// ~0.1 m per 3 deg at 2 m).
	static const Eigen::Matrix3d S = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
	const Eigen::Vector3d v_nwu = S * _drone_q_frd_ned.toRotationMatrix() * S * Eigen::Vector3d(x_in, y_in, z_in);
	// Same remap to the published frame as correctToPlatformFrame() (z_up branch).
	x_out = -v_nwu.y();
	y_out =  v_nwu.x();
	z_out =  v_nwu.z();
}

void AprilTag2Node::publish_data_center(const apriltag_msgs::msg::AprilTagDetectionArray& detections, const tf2_msgs::msg::TFMessage& transforms)
{
	if(detections.detections.size()>0)
	{
		Eigen::MatrixXd tagAreaWeights(detections.detections.size(), 2);
		geometry_msgs::msg::TransformStamped msg_relative_pose;
		geometry_msgs::msg::TransformStamped vision_pose; // ROS2-friendly internal container
		// vision_pose.pose is not used; we store position/orientation in the transform fields.
		vision_pose.transform.rotation.w = 1.0;
		vision_pose.transform.rotation.x = 0.0;
		vision_pose.transform.rotation.y = 0.0;
		vision_pose.transform.rotation.z = 0.0;
		vision_pose.transform.translation.x = 0.0;
		vision_pose.transform.translation.y = 0.0;
		vision_pose.transform.translation.z = 0.0;

		std::array<double, 7> vision_pose2;


		for( int i=0; i< detections.detections.size(); i++ ) {
			double side1 = sqrt( pow(detections.detections.at(i).corners.at(1).y - detections.detections.at(i).corners.at(0).y,2) + pow(detections.detections.at(i).corners.at(1).x - detections.detections.at(i).corners.at(0).x,2));
			double side2 = sqrt( pow(detections.detections.at(i).corners.at(2).y - detections.detections.at(i).corners.at(1).y,2) + pow(detections.detections.at(i).corners.at(2).x - detections.detections.at(i).corners.at(1).x,2));
			double side3 = sqrt( pow(detections.detections.at(i).corners.at(3).y - detections.detections.at(i).corners.at(2).y,2) + pow(detections.detections.at(i).corners.at(3).x - detections.detections.at(i).corners.at(2).x,2));
			double side4 = sqrt( pow(detections.detections.at(i).corners.at(0).y - detections.detections.at(i).corners.at(3).y,2) + pow(detections.detections.at(i).corners.at(0).x - detections.detections.at(i).corners.at(3).x,2));
			tagAreaWeights(i,0) = i;
			tagAreaWeights(i,1) = pow( (side1 + side2 + side3 + side4)/4,2 ); // weight = squared mean side length (larger/closer tag is more reliable)
		}

		double totalWeight = 0;


		int num_of_valid_ids = 0;
		std::vector<double> xs, ys, zs;

		// Platform heading: weighted circular mean (sum of sin/cos) of each
		// tag's forward axis, using the same weights as the position. Each
		// tag's rotation (from pnp(): TAG5 frame in the drone body frame, via
		// robot_T_cam) gives the TAG5 x-axis as a body-frame vector; pushing it
		// through correctToPlatformFrame() -- the same linear rotation/remap the
		// position goes through -- puts it in exactly the frame the published
		// position (and the guidance node's drone state) lives in.
		double yawSinSum = 0.0, yawCosSum = 0.0;

		for( int i = 0; i< tagAreaWeights.rows(); i++ ) {
			vision_pose.transform.translation.x += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.x * tagAreaWeights(i, 1);
			vision_pose.transform.translation.y += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.y * tagAreaWeights(i, 1);
			vision_pose.transform.translation.z += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.z * tagAreaWeights(i, 1);

			vision_pose.transform.rotation.w += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.w * tagAreaWeights(i, 1);
			vision_pose.transform.rotation.x += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.x * tagAreaWeights(i, 1);
			vision_pose.transform.rotation.y += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.y * tagAreaWeights(i, 1);
			vision_pose.transform.rotation.z += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.z * tagAreaWeights(i, 1);



			vision_pose2[0] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.x * tagAreaWeights(i, 1);
			vision_pose2[1] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.y * tagAreaWeights(i, 1);
			vision_pose2[2] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.z * tagAreaWeights(i, 1);

			vision_pose2[3] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.w * tagAreaWeights(i, 1);
			vision_pose2[4] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.x * tagAreaWeights(i, 1);
			vision_pose2[5] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.y * tagAreaWeights(i, 1);
			vision_pose2[6] += transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation.z * tagAreaWeights(i, 1);

			xs.push_back(transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.x);
			ys.push_back(transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.y);
			zs.push_back(transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.z);

			totalWeight += tagAreaWeights(i, 1);

			{
				const auto& r = transforms.transforms.at( tagAreaWeights(i, 0) ).transform.rotation;
				const Eigen::Matrix3d R = Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized().toRotationMatrix();
				double fx_w, fy_w, fz_w;
				correctToPlatformFrame3D(R(0, 0), R(1, 0), R(2, 0), fx_w, fy_w, fz_w);
				// Same convention the guidance node uses for headings in this
				// frame: forward unit vector = (sin(yaw), cos(yaw)).
				const double tagYaw = std::atan2(fx_w, fy_w);
				yawSinSum += std::sin(tagYaw) * tagAreaWeights(i, 1);
				yawCosSum += std::cos(tagYaw) * tagAreaWeights(i, 1);
			}

			double xx = transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.x;
			double yy = transforms.transforms.at( tagAreaWeights(i, 0) ).transform.translation.y;
			double rot_yaw = -1*_drone_yaw;
			auto temp = -(sinf(rot_yaw) * xx + cosf(rot_yaw) * yy);	
		}
		auto median = [](std::vector<double> v)
		{
			std::sort(v.begin(), v.end());

			size_t n = v.size();

			if(n % 2 == 0)
				return 0.5 * (v[n/2 - 1] + v[n/2]);

			return v[n/2];
		};


		vision_pose.transform.translation.x = vision_pose.transform.translation.x / totalWeight;
		vision_pose.transform.translation.y = vision_pose.transform.translation.y / totalWeight;
		vision_pose.transform.translation.z = vision_pose.transform.translation.z / totalWeight;



		vision_pose.transform.rotation.w = vision_pose.transform.rotation.w / totalWeight;
		vision_pose.transform.rotation.x = vision_pose.transform.rotation.x / totalWeight;
		vision_pose.transform.rotation.y = vision_pose.transform.rotation.y / totalWeight;
		vision_pose.transform.rotation.z = vision_pose.transform.rotation.z / totalWeight;


		vision_pose2[0] = vision_pose2[0] / totalWeight;
		vision_pose2[1] = vision_pose2[1] / totalWeight;
		vision_pose2[2] = vision_pose2[2] / totalWeight;

		vision_pose2[3] = vision_pose2[3] / totalWeight;
		vision_pose2[4] = vision_pose2[4] / totalWeight;
		vision_pose2[5] = vision_pose2[5] / totalWeight;
		vision_pose2[6] = vision_pose2[6] / totalWeight;

		double horiz_dist_norm = sqrt(pow(vision_pose2[0],2) + pow(vision_pose2[1],2));

		detectionLog << std::to_string(detections.detections.size()) + "," + std::to_string(horiz_dist_norm) + "," + std::to_string(vision_pose2[2]) + "," + std::to_string(this->now().seconds()) + "\n";

		// Rotate the (weighted-averaged) drone-body-frame estimate into the final
		// world-aligned platform-center frame, levelled with roll, pitch and yaw —
		// see correctToPlatformFrame3D().
		{
			double x_corrected, y_corrected, z_corrected;
			correctToPlatformFrame3D(vision_pose.transform.translation.x, vision_pose.transform.translation.y,
			                         vision_pose.transform.translation.z,
			                         x_corrected, y_corrected, z_corrected);
			vision_pose.transform.translation.x = x_corrected;
			vision_pose.transform.translation.y = y_corrected;
			vision_pose.transform.translation.z = z_corrected;
		}

		// checking whenever we would have anomalies in the computed errors
		if(abs(vision_pose.transform.translation.x) > _x_err_thld)
		{
			vision_pose.transform.translation.x = _previous_x_err;
			// RCLCPP_WARN(get_logger(), "X error is too high, selecting previous one!");
			_x_err_count++;
		}
		else
		{
			// if it's good instead, saving it for the next iteration
			_previous_x_err = vision_pose.transform.translation.x;
			_x_err_count = 0;
		}

		// doing the same for Y and Z
		if(abs(vision_pose.transform.translation.y) > _y_err_thld)
		{
			vision_pose.transform.translation.y = _previous_y_err;
			// RCLCPP_WARN(get_logger(), "Y error is too high, selecting previous one!");
			_y_err_count++;
		}
		else
		{
			_previous_y_err = vision_pose.transform.translation.y;
			_y_err_count = 0;
		}

		if(abs(vision_pose.transform.translation.z) > _z_err_thld)
		{
			vision_pose.transform.translation.z = _previous_z_err;
			// RCLCPP_WARN(get_logger(), "Z error is too high, selecting previous one!");
			_z_err_count++;
		}
		else
		{
			_previous_z_err = vision_pose.transform.translation.z;
			_z_err_count = 0;
		}
		
		// _handler.publish("apriltag_vision_system",&vision_pose);
		// A NaN pose (e.g. all tag weights zero) is not published at all. It used to go out
		// as -1.0, which the guidance read as a real 1 m camera distance: one such frame
		// put the pad ~0.65 m too high and lifted the INIT height for the whole attempt.
		if (!std::isfinite(vision_pose.transform.translation.x) ||
		    !std::isfinite(vision_pose.transform.translation.y) ||
		    !std::isfinite(vision_pose.transform.translation.z)) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
				"[vision] invalid (NaN) platform pose: frame not published");
			return;
		}
		geometry_msgs::msg::TransformStamped msg_tf;
		const double fx = vision_pose.transform.translation.x;
		const double fy = vision_pose.transform.translation.y;
		const double fz = vision_pose.transform.translation.z;

		// ── Validity detection: max velocity + shaking ──────────────────────────
		// Computed and logged (RCLCPP_WARN) but not currently published -- see
		// the TODO where /platform_center is filled.
		bool valid = true;
		const rclcpp::Time now = this->now();

		// (1) Max velocity: reject if the platform position jumps faster than the limit.
		if(!_first_vision_run)
		{
			const double dt = (now - _last_vision_time).seconds();
			if(dt > 0.001)
			{
				const double vel = sqrt(pow(fx - _prev_vision_x, 2) +
				                             pow(fy - _prev_vision_y, 2)) / dt;
				if(vel > _max_vision_velocity)
				{
					valid = false;
					RCLCPP_WARN(get_logger(),
						"[vision] invalid: velocity %.2f m/s > %.2f", vel, _max_vision_velocity);
				}
			}
		}

		// (2) Shaking: reject if the positional spread over a short window is too high.
		_shake_buf_x.push_back(fx);
		_shake_buf_y.push_back(fy);
		if(_shake_buf_x.size() > _shake_window)
		{
			_shake_buf_x.pop_front();
			_shake_buf_y.pop_front();
		}
		if(_shake_buf_x.size() == _shake_window)
		{
			auto stddev = [](const std::deque<double>& b)
			{
				double mean = 0.0;
				for(double v : b) mean += v;
				mean /= b.size();
				double var = 0.0;
				for(double v : b) var += (v - mean) * (v - mean);
				return sqrt(var / b.size());
			};
			const double spread = sqrt(pow(stddev(_shake_buf_x), 2) +
			                                pow(stddev(_shake_buf_y), 2));
			if(spread > _shake_std_thld)
			{
				valid = false;
				RCLCPP_WARN(get_logger(),
					"[vision] invalid: shaking, positional std %.3f m > %.3f", spread, _shake_std_thld);
			}
		}

		_prev_vision_x    = fx;
		_prev_vision_y    = fy;
		_last_vision_time = now;
		_first_vision_run = false;

		msg_tf.transform.translation.x = fx;
		msg_tf.transform.translation.y = fy;
		msg_tf.transform.translation.z = fz;
		// Frame: origin at the drone, axes world-aligned (correctToPlatformFrame()
		// removes the drone's heading). The translation is the drone->platform
		// offset; the rotation is the platform's absolute heading in those axes.
		// Stamp = the camera frame's capture time, so consumers can detect new
		// frames and time-difference them.
		msg_tf.header.stamp    = detections.header.stamp;
		msg_tf.header.frame_id = "drone_world_aligned";
		msg_tf.child_frame_id  = "platform_center";
		// Rotation = platform heading as a pure yaw quaternion, in the same
		// frame as the translation (forward = (sin(yaw), cos(yaw))). The
		// validity flag that used to be carried in rotation.w (leaving x/y/z at
		// 0, so the guidance node always read a relative yaw of 0) is no longer
		// published; AutomaticNode ignored it anyway (IsValid = true).
		// TODO(improvement stage): give validity a proper channel.
		(void)valid;
		{
			const double platYaw = std::atan2(yawSinSum, yawCosSum);
			msg_tf.transform.rotation.w = std::cos(platYaw / 2.0);
			msg_tf.transform.rotation.x = 0.0;
			msg_tf.transform.rotation.y = 0.0;
			msg_tf.transform.rotation.z = std::sin(platYaw / 2.0);
		}
		pub_platformCenter->publish(msg_tf);

		geometry_msgs::msg::TransformStamped gt_msg_tf;
		pub_platformCenter->publish(msg_tf);
		gt_msg_tf.transform.translation.x = 2 - _drone_pose.transform.translation.x;
		gt_msg_tf.transform.translation.y = -2 - _drone_pose.transform.translation.y;
		pub_platformCenter_gt->publish(gt_msg_tf);
	}
}


void AprilTag2Node::getPose(const matd_t& H, geometry_msgs::msg::Transform& t, const int ID, const bool z_up)
{
	const Eigen::Map<const Mat3> Hm(H.data);

	// compute extrinsic camera parameter
	// https://dsp.stackexchange.com/a/2737/31703
	// H = K * T  =>  T = K^(-1) * H
	const Mat3 T = K.inverse() * Hm / Hm(2, 2);
	Mat3 R;
	R.col(0) = T.col(0).normalized();
	R.col(1) = T.col(1).normalized();
	R.col(2) = R.col(0).cross(R.col(1));

	if(z_up) {
		// z_up convention: flip Y and Z axes to match coordinate system
		R.col(1) *= -1;
		R.col(2) *= -1;
	}

	// the corner coordinates of the tag in the canonical frame are (+/-1, +/-1)
	// hence the scale is half of the edge size
	std::cout << "platform_tags[ID]  " << platform_tags[ID]  << std::endl;
	const Eigen::Vector3d tt = T.rightCols<1>() / ((T.col(0).norm() + T.col(1).norm()) / 2.0) * (platform_tags[ID] / 2.0);

	Eigen::Matrix4d pose;

	pose << R(0,0), R(0,1), R(0,2), tt[0],
				R(1,0), R(1,1), R(1,2), tt[1],
				R(2,0), R(2,1), R(2,2), tt[2],
					 0,      0,      0,     1;

	// RCLCPP_INFO(get_logger(), "TAG RECOGNIZED, ID: %li ", ID);


	pose = pose * _tagToRef.at(ID);

	pose = _robotTcam * pose;

	const Eigen::Quaterniond q(R);

	t.translation.x = pose(0, 3);
	t.translation.y = pose(1, 3);
	t.translation.z = pose(2, 3);
	t.rotation.w = q.w();
	t.rotation.x = q.x();
	t.rotation.y = q.y();
	t.rotation.z = q.z();
}

double AprilTag2Node::movingFilter(double raw, std::queue<double> *queue_t, double *integral){

	int window = 120;
	if(queue_t->size() == window){

		*integral += raw - queue_t->front();
		queue_t->pop();

	}
	else
		*integral +=raw;

	queue_t->push(raw);

	return *integral/queue_t->size();


}

void AprilTag2Node::toEulerAngle(double quaternion[], double *Roll, double *Pitch, double *Yaw){

	//roll (x-axis rotation)
	double sinr_cosp = 2.0 *( quaternion[0]*quaternion[1] + quaternion[2]*quaternion[3] );
	double cosr_cosp = 1.0 - 2.0*( quaternion[1]*quaternion[1] + quaternion[2]*quaternion[2] );

	*Roll = atan2( sinr_cosp, cosr_cosp );

	//pitch (y-axis rotation)
	double sinp = 2.0*( quaternion[0]*quaternion[2] + quaternion[3]*quaternion[1] );

	if( fabs(sinp) >= 1 )

		*Pitch = copysign(M_PI/2,sinp); //use 90 degrees if out of range

	else
		*Pitch = asin(sinp);

	//yaw (z-axis rotation)
	double siny_cosp = 2.0 *( quaternion[0]*quaternion[3] + quaternion[1]*quaternion[2] );
	double cosy_cosp = 1.0 - 2.0*( quaternion[2]*quaternion[2] + quaternion[3]*quaternion[3] );
	*Yaw = atan2(siny_cosp,cosy_cosp);

}

void AprilTag2Node::getDroneOdometry(const px4_msgs::msg::VehicleOdometry::SharedPtr msg_odom)
{
	// PX4 NED→ROS ENU: swap X/Y axes, negate Z
	_drone_pose.transform.translation.x =  msg_odom->position[1];
	_drone_pose.transform.translation.y =  msg_odom->position[0];
	_drone_pose.transform.translation.z =  -msg_odom->position[2];

	_drone_pose.transform.rotation.w = msg_odom->q[0];
	_drone_pose.transform.rotation.x = msg_odom->q[1];
	_drone_pose.transform.rotation.y = msg_odom->q[2];
	_drone_pose.transform.rotation.z = msg_odom->q[3];

	_drone_q_frd_ned = Eigen::Quaterniond(msg_odom->q[0], msg_odom->q[1], msg_odom->q[2], msg_odom->q[3]).normalized();
	_drone_yaw = atan2(2.0 * (msg_odom->q[0]*msg_odom->q[3] + msg_odom->q[1]*msg_odom->q[2]), 1.0 - 2.0 * (msg_odom->q[2]*msg_odom->q[2] + msg_odom->q[3]*msg_odom->q[3])); // yaw from quaternion [w,x,y,z]
}

double AprilTag2Node::getMedian(std::deque<double> buffer) {
    std::vector<double> sort_vec(buffer.begin(), buffer.end());
    std::sort(sort_vec.begin(), sort_vec.end());
    return sort_vec[sort_vec.size() / 2];
}

geometry_msgs::msg::Transform
AprilTag2Node::pnp(apriltag_detection_t* const detection, const std::array<double, 4>& intr, double tagsize, int tag_id)
{
    const std::vector<cv::Point3d> objectPoints{
        {-tagsize / 2, -tagsize / 2, 0},
        {+tagsize / 2, -tagsize / 2, 0},
        {+tagsize / 2, +tagsize / 2, 0},
        {-tagsize / 2, +tagsize / 2, 0},
    };

    const std::vector<cv::Point2d> imagePoints{
        {detection->p[0][0], detection->p[0][1]},
        {detection->p[1][0], detection->p[1][1]},
        {detection->p[2][0], detection->p[2][1]},
        {detection->p[3][0], detection->p[3][1]},
    };

    cv::Matx33d cameraMatrix;
    cameraMatrix(0, 0) = intr[0];// fx
    cameraMatrix(1, 1) = intr[1];// fy
    cameraMatrix(0, 2) = intr[2];// cx
    cameraMatrix(1, 2) = intr[3];// cy

    // IPPE returns both solutions for the planar-target ambiguity, ranked by
    // reprojection error. We then pick the solution closest to the previous
    // tvec for this tag (temporal consistency), falling back to solution[0]
    // on the first frame.
    std::vector<cv::Mat> rvecs, tvecs;
    std::vector<double> reprojErrors;
    cv::solvePnPGeneric(objectPoints, imagePoints, cameraMatrix, cv::noArray(),
                        rvecs, tvecs, false, cv::SOLVEPNP_IPPE,
                        cv::noArray(), cv::noArray(), reprojErrors);

    int chosen = 0;
    if (rvecs.size() >= 2) {
        cv::Mat R0, R1;
        cv::Rodrigues(rvecs[0], R0);
        cv::Rodrigues(rvecs[1], R1);
        // R(2,2) < 0  →  tag normal points toward camera  →  correct solution
        if (R0.at<double>(2,2) >= 0 && R1.at<double>(2,2) < 0)
            chosen = 1;
    }

    cv::Mat rvec = rvecs[chosen];
    cv::Mat tvec = tvecs[chosen];
	Eigen::Matrix4d pose;
	cv::Mat R_cv;
	cv::Rodrigues(rvec, R_cv);
	if (z_up) {
		// z_up convention: flip Y and Z axes to match coordinate system
		R_cv.col(1) *= -1;
    	R_cv.col(2) *= -1;
	}
	double cos_angle = std::fabs(R_cv.at<double>(2, 2));
	// RCLCPP_INFO(get_logger(), "[ippe] id=%d cos_angle=%.3f reproj_err1=%.3f reproj_err2=%.3f chosen=%d",
    // tag_id, cos_angle, reprojErrors[1], reprojErrors[2], chosen);

	pose = Eigen::Matrix4d::Identity();
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			pose(i, j) = R_cv.at<double>(i, j);
		}
		pose(i, 3) = tvec.at<double>(i);
	}

	pose = pose * _tagToRef.at(detection->id);

	pose = _robotTcam * pose;
	Eigen::Matrix3d final_rotation = pose.block<3, 3>(0, 0);
	Eigen::Quaterniond q(final_rotation);
	geometry_msgs::msg::Transform t;
	t.translation.x = pose(0, 3);
	t.translation.y = pose(1, 3);
	t.translation.z = pose(2, 3);
	t.rotation.w = q.w();
	t.rotation.x = q.x();
	t.rotation.y = q.y();
	t.rotation.z = q.z();
	return t;
}
geometry_msgs::msg::Transform
AprilTag2Node::toMsg(const std::pair<cv::Mat_<double>, cv::Mat_<double>>& pose)
{
    assert((pose.first.rows == 3 && pose.first.cols == 1) || (pose.first.rows == 1 && pose.first.cols == 3));
    assert((pose.second.rows == 3 && pose.second.cols == 1) || (pose.second.rows == 1 && pose.second.cols == 3));

    // convert compact rotation vector to angle-axis to quaternion
    const Eigen::Map<const Eigen::Vector3d> rvec(reinterpret_cast<double*>(pose.second.data));
    const Eigen::Quaterniond q({rvec.norm(), rvec.normalized()});

    geometry_msgs::msg::Transform t;
    convert(pose.first, t.translation);
    convert(q, t.rotation);
    return t;
}
void AprilTag2Node::convert(const Eigen::Quaterniond& eigen_quat, geometry_msgs::msg::Quaternion& msg_quat)
{
    msg_quat.w = eigen_quat.w();
    msg_quat.x = eigen_quat.x();
    msg_quat.y = eigen_quat.y();
    msg_quat.z = eigen_quat.z();
}
void AprilTag2Node::convert(const cv::Mat_<double>& vec, geometry_msgs::msg::Vector3& msg_vec)
{
    assert((vec.rows == 3 && vec.cols == 1) || (vec.rows == 1 && vec.cols == 3));

    msg_vec.x = vec.at<double>(0);
    msg_vec.y = vec.at<double>(1);
    msg_vec.z = vec.at<double>(2);
}

std::map<std::string, apriltag_family_t *(*)(void)> AprilTag2Node::tag_create =
{
	{"16h5", tag16h5_create},
	{"25h9", tag25h9_create},
	{"36h11", tag36h11_create},
};

std::map<std::string, void (*)(apriltag_family_t*)> AprilTag2Node::tag_destroy =
{
	{"16h5", tag16h5_destroy},
	{"25h9", tag25h9_destroy},
	{"36h11", tag36h11_destroy},
};

CLASS_LOADER_REGISTER_CLASS(AprilTag2Node, rclcpp::Node)

void AprilTag2Node::loadCameraAndPadParams()
{
	// Camera intrinsics [pixels].
	const double fx = declare_parameter<double>("camera.fx");
	const double fy = declare_parameter<double>("camera.fy");
	const double cx = declare_parameter<double>("camera.cx");
	const double cy = declare_parameter<double>("camera.cy");
	K << fx, 0, cx, 0, fy, cy, 0, 0, 1;
	intrinsics = {fx, fy, cx, cy};

	// Camera pose in the drone body frame: R = Rz(yaw) * Ry(pitch) * Rx(roll).
	const double mx    = declare_parameter<double>("camera_mount.x");
	const double my    = declare_parameter<double>("camera_mount.y");
	const double mz    = declare_parameter<double>("camera_mount.z");
	const double roll  = declare_parameter<double>("camera_mount.roll");
	const double pitch = declare_parameter<double>("camera_mount.pitch");
	const double yaw   = declare_parameter<double>("camera_mount.yaw");
	const Eigen::Matrix3d R = (Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
	                           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
	                           Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX())).toRotationMatrix();
	_robotTcam = Eigen::Matrix4d::Identity();
	_robotTcam.block<3, 3>(0, 0) = R;
	_robotTcam(0, 3) = mx;
	_robotTcam(1, 3) = my;
	_robotTcam(2, 3) = mz;

	// Pad layout: per tag, its edge size and where the pad reference point is
	// in that tag's own frame.
	const auto ids   = declare_parameter<std::vector<int64_t>>("tags.ids");
	const auto sizes = declare_parameter<std::vector<double>>("tags.size");
	const auto refX  = declare_parameter<std::vector<double>>("tags.ref_x");
	const auto refY  = declare_parameter<std::vector<double>>("tags.ref_y");
	if (ids.empty() || sizes.size() != ids.size() || refX.size() != ids.size() || refY.size() != ids.size())
		throw std::runtime_error("tags.ids, tags.size, tags.ref_x and tags.ref_y must be non-empty and the same length");
	for (size_t i = 0; i < ids.size(); ++i) {
		const int id = static_cast<int>(ids[i]);
		if (_tagToRef.count(id))
			throw std::runtime_error("tags.ids lists tag " + std::to_string(id) + " twice");
		Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
		T(0, 3) = refX[i];
		T(1, 3) = refY[i];
		_tagToRef[id]     = T;
		platform_tags[id] = sizes[i];
	}
	RCLCPP_INFO(get_logger(), "camera fx=%.2f fy=%.2f cx=%.2f cy=%.2f, mount (%.3f, %.3f, %.3f) rpy (%.3f, %.3f, %.3f), %zu pad tags",
	            fx, fy, cx, cy, mx, my, mz, roll, pitch, yaw, ids.size());
}
