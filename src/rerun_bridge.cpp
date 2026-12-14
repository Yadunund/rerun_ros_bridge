// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

// A generic ROS 2 -> Rerun bridge, as a composable node.
//
// Load it into the same container as the image publishers with
// use_intra_process_comms so frames arrive by pointer. It serves a Rerun gRPC
// stream that the stock web or native viewer connects to, and can archive the
// same data to an .rrd file.
//
// Nothing here is specific to any application: what to log is configured by
// parameters (topic -> entity path). Topics of any type can be logged as text:
// their type is discovered at runtime and rendered through introspection.
// Spatial topics (point clouds, laser scans, grids, paths, odometry, poses, markers) are discovered the same
// way and converted to Rerun archetypes placed in their ROS frame.

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rerun.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "rerun_ros_bridge/bind_address.hpp"
#include "rerun_ros_bridge/image_conversion.hpp"
#include "rerun_ros_bridge/message_to_yaml.hpp"
#include "rerun_ros_bridge/rerun_bridge.hpp"
#include "rerun_ros_bridge/spatial_conversion.hpp"
#include "rerun_ros_bridge/urdf_frames.hpp"

namespace rerun_ros_bridge
{

class RerunBridge : public rclcpp::Node
{
public:
  explicit RerunBridge(const rclcpp::NodeOptions & options)
  : rclcpp::Node("rerun_bridge", options),
    rec_(declare_stream_parameters())
  {
    const bool serve = declare_parameter<bool>("serve_grpc", true);
    const auto bind_ip = server_address(declare_parameter<std::string>("grpc_bind", "127.0.0.1"));
    const auto port = static_cast<uint16_t>(declare_parameter<int>("grpc_port", 9876));
    const auto memory_limit = declare_parameter<std::string>("server_memory_limit", "64MiB");
    // A viewer that connects late gets live data first and the backlog after it, newest
    // to oldest; oldest-first replays the whole backlog before anything live.
    const bool newest_first = declare_parameter<bool>("playback_newest_first", true);
    const bool save = declare_parameter<bool>("save_rrd", false);
    const auto recording_dir = declare_parameter<std::string>("recording_dir", "");
    // "record" keeps every frame on the timeline, so the viewer can scrub back through it
    // and holds all of it. "live" logs sensor and state data as static: the viewer keeps
    // only the newest frame per entity, so its memory stays flat.
    const auto mode = declare_parameter<std::string>("mode", "record");
    live_ = mode == "live";
    if (!live_ && mode != "record") {
      RCLCPP_WARN(get_logger(), "Unknown mode '%s', using record", mode.c_str());
    }

    image_period_ = std::chrono::duration<double>(
      1.0 / std::max(0.01, declare_parameter<double>("image_rate_hz", 5.0)));
    image_max_width_ = static_cast<uint32_t>(declare_parameter<int>("image_max_width", 640));
    pointcloud_period_ = std::chrono::duration<double>(
      1.0 / std::max(0.01, declare_parameter<double>("pointcloud_rate_hz", 5.0)));
    pointcloud_stride_ = static_cast<size_t>(
      std::max<int64_t>(1, declare_parameter<int>("pointcloud_stride", 1)));
    // Clouds with more points are strided down to this many; 0 disables the cap.
    pointcloud_max_points_ = static_cast<size_t>(
      std::max<int64_t>(0, declare_parameter<int>("pointcloud_max_points", 100000)));
    laserscan_period_ = period_from_hz(declare_parameter<double>("laserscan_rate_hz", 5.0));
    odometry_period_ = period_from_hz(declare_parameter<double>("odometry_rate_hz", 10.0));
    // Positions kept in an odometry trail; 0 draws no trail.
    odometry_trail_length_ = static_cast<size_t>(
      std::max<int64_t>(0, declare_parameter<int>("odometry_trail_length", 500)));
    // Arrows drawn for poses and odometry, and the sigma of the position covariance ellipse.
    pose_arrow_length_ = static_cast<float>(declare_parameter<double>("pose_arrow_length", 0.5));
    pose_arrow_radius_ = static_cast<float>(declare_parameter<double>("pose_arrow_radius", 0.02));
    covariance_sigma_ = declare_parameter<double>("covariance_sigma", 2.0);
    path_radius_ = static_cast<float>(declare_parameter<double>("path_radius", 0.05));
    // 0 disables a limit. TF and joint states arrive at 100 Hz or more, far above
    // what a viewer needs; grid maps are large.
    tf_period_ = period_from_hz(declare_parameter<double>("tf_rate_hz", 0.0));
    joint_period_ = period_from_hz(declare_parameter<double>("joint_states_rate_hz", 0.0));
    grid_map_period_ = period_from_hz(declare_parameter<double>("grid_map_rate_hz", 0.0));
    // Markers are recorded on every message and logged, whole, at most this often; text
    // topics drop messages beyond this rate before deserializing them.
    marker_period_ = period_from_hz(declare_parameter<double>("marker_rate_hz", 0.0));
    text_period_ = period_from_hz(declare_parameter<double>("text_rate_hz", 0.0));
    // The gRPC server keeps a bounded backlog for viewers that connect later, so what is
    // logged once (a latched map, an unchanged camera pinhole) eventually drops out of it.
    // Such state is logged again after this many quiet seconds; 0 disables.
    relog_period_ = std::chrono::duration<double>(
      std::max(0.0, declare_parameter<double>("relog_period", 10.0)));
    // Dropped from every TF and header frame id, so frames published with a
    // robot_state_publisher frame_prefix match the URDF's link names.
    tf_frame_prefix_ = declare_parameter<std::string>("tf_frame_prefix", "");
    // Frame for messages published with an empty header.frame_id, as RViz assumes
    // its fixed frame for them.
    default_frame_ = declare_parameter<std::string>("default_frame", "");
    // Axis convention of camera_info frames: ROS optical frames are RDF (x right,
    // y down, z forward); simulators that publish USD camera frames need RUB.
    camera_xyz_ = declare_parameter<std::string>("camera_xyz", "RDF");

    setup_sinks(serve, bind_ip, port, memory_limit, newest_first, save, recording_dir);
    // ROS frames are right-handed with z up (REP 103).
    rec_.log_static("/", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
    if (live_ && relog_period_.count() > 0.0) {
      // Live data is all static, and the server drops the oldest static data first, so
      // what is logged once (the view coordinates, the robot model, static transforms)
      // is logged again to stay in the backlog for viewers that connect later.
      add_timer(relog_period_, [this]() {relog_live_state();},
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
    }

    // A saved Rerun blueprint (.rbl) to send as the viewer layout.
    const auto blueprint_file = declare_parameter<std::string>("blueprint_file", "");
    if (!blueprint_file.empty()) {
      send_blueprint(blueprint_file);
    }

    // Each subscription gets its own callback group so a slow image conversion
    // never delays joint states when the container runs a multi-threaded
    // executor.
    auto image_topics = declare_parameter<std::vector<std::string>>(
      "image_topics", std::vector<std::string>{});
    auto image_entities = declare_parameter<std::vector<std::string>>(
      "image_entities", std::vector<std::string>{});
    subscribe_images(image_topics, image_entities);

    auto compressed_topics = declare_parameter<std::vector<std::string>>(
      "compressed_image_topics", std::vector<std::string>{});
    auto compressed_entities = declare_parameter<std::vector<std::string>>(
      "compressed_image_entities", std::vector<std::string>{});
    subscribe_compressed_images(compressed_topics, compressed_entities);

    // CameraInfo intrinsics become a Pinhole on an image entity, so the 3D view
    // projects that image at the camera pose.
    auto camera_info_topics = declare_parameter<std::vector<std::string>>(
      "camera_info_topics", std::vector<std::string>{});
    auto camera_info_entities = declare_parameter<std::vector<std::string>>(
      "camera_info_entities", std::vector<std::string>{});
    subscribe_camera_infos(camera_info_topics, camera_info_entities);

    text_topics_ = declare_parameter<std::vector<std::string>>("text_topics", std::vector<std::string>{});
    text_entities_ = declare_parameter<std::vector<std::string>>("text_entities", std::vector<std::string>{});
    // "log" appends each message to a TextLog; "document" shows the latest as a TextDocument.
    text_modes_ = declare_parameter<std::vector<std::string>>("text_modes", std::vector<std::string>{});
    spatial_topics_ = declare_parameter<std::vector<std::string>>(
      "spatial_topics", std::vector<std::string>{});
    spatial_entities_ = declare_parameter<std::vector<std::string>>(
      "spatial_entities", std::vector<std::string>{});
    // Grids on these topics, and on any topic whose name contains "costmap", use the
    // navigation costmap colormap; other grids use the RViz map colormap.
    grid_map_costmap_topics_ = declare_parameter<std::vector<std::string>>(
      "grid_map_costmap_topics", std::vector<std::string>{});
    // Callback groups are created up front: groups created later, from within a
    // timer callback, are not picked up by the executor the node is spinning on.
    for (size_t i = 0; i < text_topics_.size(); ++i) {
      text_groups_.push_back(
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
    }
    for (size_t i = 0; i < spatial_topics_.size(); ++i) {
      spatial_groups_.push_back(
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
    }
    if (!text_topics_.empty() || !spatial_topics_.empty()) {
      // Types are only known once someone publishes, so keep looking until every topic is found.
      discover_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {discover_topics();});
    }

    // The robot model: the URDF goes to Rerun's importer, which names a transform frame
    // after each link, and TF moves those frames.
    const auto description_topic = declare_parameter<std::string>("robot_description_topic", "");
    robot_entity_ = declare_parameter<std::string>("robot_entity", "robot");
    robot_collision_ = declare_parameter<bool>("robot_collision", false);
    expect_description_ = !description_topic.empty();
    if (!description_topic.empty()) {
      description_sub_ = create_subscription<std_msgs::msg::String>(
        description_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {on_robot_description(*msg);});
    }
    if (declare_parameter<bool>("log_tf", false)) {
      auto group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions opts;
      opts.callback_group = group;
      tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {on_tf(*msg, false);}, opts);
      tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {on_tf(*msg, true);}, opts);
    }

    const auto joint_topic = declare_parameter<std::string>("joint_states_topic", "");
    joint_entity_ = declare_parameter<std::string>("joint_states_entity", "joints");
    if (!joint_topic.empty()) {
      auto group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions opts;
      opts.callback_group = group;
      joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        joint_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {on_joint_state(*msg);}, opts);
    }
  }

private:
  // Runs before rec_ is built: the SDK reads its batching settings from the environment when
  // the stream is created. The batcher sends what has been logged every flush_period, so a
  // frame waits up to that long before any viewer receives it; an RERUN_FLUSH_TICK_SECS
  // already in the environment takes precedence. Returns the application id.
  std::string declare_stream_parameters()
  {
    const double flush_period = declare_parameter<double>("flush_period", 0.02);
    if (flush_period > 0.0) {
      setenv("RERUN_FLUSH_TICK_SECS", std::to_string(flush_period).c_str(), /*overwrite=*/0);
    }
    return declare_parameter<std::string>("application_id", "ros");
  }

  void setup_sinks(
    bool serve, const std::string & bind_ip, uint16_t port, const std::string & memory_limit,
    bool newest_first, bool save, const std::string & recording_dir)
  {
    // Sinks hold string_views into their own members (and into ours), so they
    // are kept as named locals and passed to set_sinks directly rather than
    // converted to LogSink and stored.
    if (save && !recording_dir.empty()) {
      std::filesystem::create_directories(recording_dir);
      const auto stamp = std::chrono::system_clock::now().time_since_epoch();
      rrd_path_ = (std::filesystem::path(recording_dir) /
        ("recording_" + std::to_string(
          std::chrono::duration_cast<std::chrono::seconds>(stamp).count()) + ".rrd")).string();
    }
    // Any origin may connect: the viewer tab is served from a different port.
    const rerun::GrpcServerSink grpc(bind_ip, port, memory_limit,
      newest_first ? rerun::PlaybackBehavior::NewestFirst : rerun::PlaybackBehavior::OldestFirst,
      {"*"});
    const rerun::FileSink file{rrd_path_};
    if (serve && !is_loopback_address(bind_ip)) {
      RCLCPP_WARN(get_logger(),
        "Serving the stream on %s:%u: anyone who can reach that address can watch it, with no "
        "password and no encryption", bind_ip.c_str(), port);
    }

    rerun::Error err;
    if (serve && !rrd_path_.empty()) {
      err = rec_.set_sinks(grpc, file);
    } else if (serve) {
      err = rec_.set_sinks(grpc);
    } else if (!rrd_path_.empty()) {
      err = rec_.set_sinks(file);
    }
    if (err.is_err()) {
      RCLCPP_ERROR(get_logger(), "Failed to set up Rerun sinks: %s", err.description.c_str());
      return;
    }
    const char * flush_tick = std::getenv("RERUN_FLUSH_TICK_SECS");
    RCLCPP_INFO(get_logger(),
      "Rerun: mode=%s flush=%s grpc=%s port=%u backlog=%s playback=%s rrd=%s",
      live_ ? "live" : "record", flush_tick ? flush_tick : "default", serve ? "on" : "off", port,
      memory_limit.c_str(),
      newest_first ? "newest-first" : "oldest-first",
      rrd_path_.empty() ? "off" : rrd_path_.c_str());
  }

  void subscribe_images(
    const std::vector<std::string> & topics, const std::vector<std::string> & entities)
  {
    for (size_t i = 0; i < topics.size(); ++i) {
      const std::string entity = i < entities.size() ? entities[i] : topics[i];
      raw_image_entities_.insert(entity);
      image_subs_.push_back(subscribe_rate_limited<sensor_msgs::msg::Image>(
        topics[i], rclcpp::SensorDataQoS(), entity, image_period_,
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
        [this, entity](const sensor_msgs::msg::Image & msg) {on_image(entity, msg);}));
    }
  }

  void subscribe_camera_infos(
    const std::vector<std::string> & topics, const std::vector<std::string> & entities)
  {
    for (size_t i = 0; i < topics.size(); ++i) {
      const std::string entity = i < entities.size() ? entities[i] : topics[i];
      camera_info_subs_.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(
        topics[i], rclcpp::SensorDataQoS(),
        [this, entity](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          on_camera_info(entity, *msg);
        }));
    }
  }

  // The pinhole describes the image as logged: raw images may be downscaled by
  // pack_image's stride, compressed ones pass through at full resolution.
  void on_camera_info(const std::string & entity, const sensor_msgs::msg::CameraInfo & msg)
  {
    const bool downscaled = raw_image_entities_.count(entity) > 0;
    const float scale = downscaled ?
      1.f / static_cast<float>(downscale_stride(msg.width, image_max_width_)) : 1.f;
    const float fx = static_cast<float>(msg.k[0]) * scale;
    const float fy = static_cast<float>(msg.k[4]) * scale;
    const float cx = static_cast<float>(msg.k[2]) * scale;
    const float cy = static_cast<float>(msg.k[5]) * scale;
    const float width = std::floor(static_cast<float>(msg.width) * scale);
    const float height = std::floor(static_cast<float>(msg.height) * scale);
    const std::string camera_frame = frame(msg.header.frame_id);
    if (camera_frame.empty()) {
      warn_once(entity, "camera_info without a frame_id");
      return;
    }
    {
      // Intrinsics are constant in practice; log them again only when they change, or
      // after relog_period so they stay in the server's backlog.
      const auto key = std::make_tuple(fx, fy, cx, cy, width, height, camera_frame);
      const auto now = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(pinhole_mutex_);
      auto it = pinholes_.find(entity);
      if (it != pinholes_.end() && it->second.first == key &&
        (relog_period_.count() <= 0.0 || now - it->second.second < relog_period_))
      {
        return;
      }
      pinholes_[entity] = {key, now};
    }
    set_time();
    // Column-major K.
    const rerun::components::PinholeProjection image_from_camera(
      std::array<float, 9>{fx, 0.f, 0.f, 0.f, fy, 0.f, cx, cy, 1.f});
    log_state(entity, rerun::Pinhole(image_from_camera)
      .with_resolution(width, height)
      .with_camera_xyz(camera_axes())
      .with_parent_frame(camera_frame));
  }

  void subscribe_compressed_images(
    const std::vector<std::string> & topics, const std::vector<std::string> & entities)
  {
    for (size_t i = 0; i < topics.size(); ++i) {
      const std::string entity = i < entities.size() ? entities[i] : topics[i];
      compressed_subs_.push_back(subscribe_rate_limited<sensor_msgs::msg::CompressedImage>(
        topics[i], rclcpp::SensorDataQoS(), entity, image_period_,
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
        [this, entity](const sensor_msgs::msg::CompressedImage & msg) {
          on_compressed_image(entity, msg);
        }));
    }
  }

  static std::chrono::duration<double> period_from_hz(double hz)
  {
    return std::chrono::duration<double>(hz > 0.0 ? 1.0 / hz : 0.0);
  }

  using LastLogged = std::unordered_map<std::string, std::chrono::steady_clock::time_point>;

  // Rate-limit per entity so a 30 fps camera or a lidar does not flood the viewer.
  // A zero period never limits.
  static bool due_in(
    LastLogged & last, const std::string & key, std::chrono::duration<double> period)
  {
    if (period.count() <= 0.0) {
      return true;
    }
    const auto now = std::chrono::steady_clock::now();
    auto it = last.find(key);
    if (it != last.end() && now - it->second < period) {
      return false;
    }
    last[key] = now;
    return true;
  }

  bool due(const std::string & entity, std::chrono::duration<double> period)
  {
    if (period.count() <= 0.0) {
      return true;
    }
    std::lock_guard<std::mutex> lock(rate_mutex_);
    return due_in(last_logged_, entity, period);
  }

  // The timeline follows this node's clock: simulation time from /clock when use_sim_time
  // is set, shown as elapsed time, otherwise wall-clock time, shown as a date.
  void set_time()
  {
    const auto clock = get_clock();
    const int64_t nanos = clock->now().nanoseconds();
    if (clock->ros_time_is_active()) {
      rec_.set_time_duration_nanos("ros_time", nanos);
    } else {
      rec_.set_time_timestamp_nanos_since_epoch("ros_time", nanos);
    }
  }

  // Sensor and state data: on the timeline in record mode, static (newest only) in live mode.
  template<typename... Ts>
  void log_state(const std::string & entity, const Ts &... as_components)
  {
    rec_.log_with_static(entity, live_, as_components...);
  }

  void relog_live_state()
  {
    rec_.log_static("/", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
    std::string description;
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      description = description_;
      for (const auto & [child, t] : static_transforms_) {
        transforms.push_back(t);
      }
    }
    if (!description.empty()) {
      log_description(description);
    }
    for (const auto & t : transforms) {
      log_transform(t, frame(t.child_frame_id), true);
    }
  }

  // A ROS frame id as a Rerun transform frame: tf2 ignores a leading slash, the
  // configured prefix is dropped so TF frames match URDF link names, and an empty
  // id falls back to default_frame.
  std::string frame(const std::string & id) const
  {
    std::string f = id;
    if (!f.empty() && f.front() == '/') {
      f.erase(0, 1);
    }
    if (!tf_frame_prefix_.empty() && f.rfind(tf_frame_prefix_, 0) == 0) {
      f.erase(0, tf_frame_prefix_.size());
    }
    return f.empty() ? default_frame_ : f;
  }

  void on_image(const std::string & entity, const sensor_msgs::msg::Image & msg)
  {
    const auto info = lookup_encoding(msg.encoding);
    if (!info) {
      RCLCPP_WARN_ONCE(get_logger(), "Unsupported image encoding '%s' on %s", msg.encoding.c_str(),
        entity.c_str());
      return;
    }
    rerun::WidthHeight resolution{msg.width, msg.height};
    rerun::Collection<uint8_t> bytes;
    if (needs_repack(msg.width, msg.step, *info, msg.is_bigendian, image_max_width_)) {
      auto packed = pack_image(msg.data.data(), msg.data.size(), msg.width, msg.height,
        msg.step, *info, msg.is_bigendian, image_max_width_);
      if (packed.width == 0) {
        RCLCPP_WARN_ONCE(get_logger(), "Malformed image on %s", entity.c_str());
        return;
      }
      resolution = {packed.width, packed.height};
      bytes = rerun::Collection<uint8_t>::take_ownership(std::move(packed.bytes));
    } else {
      // Already tightly packed, little-endian and at the logged size, so Rerun reads
      // the ROS buffer in place. Borrowed, not copied: log() serialises before returning.
      const size_t size = static_cast<size_t>(msg.step) * msg.height;
      if (size == 0 || msg.data.size() < size) {
        RCLCPP_WARN_ONCE(get_logger(), "Malformed image on %s", entity.c_str());
        return;
      }
      bytes = rerun::Collection<uint8_t>::borrow(msg.data.data(), size);
    }

    set_time();
    const auto datatype = static_cast<rerun::encodings::ChannelDatatype>(info->channel_datatype);
    if (info->layout == PixelLayout::kDepth) {
      log_state(entity, rerun::DepthImage(std::move(bytes), resolution, datatype)
        .with_meter(info->depth_meter));
    } else {
      log_state(entity, rerun::Image(std::move(bytes), resolution,
        static_cast<rerun::encodings::ColorModel>(info->color_model), datatype));
    }
  }

  void on_compressed_image(const std::string & entity, const sensor_msgs::msg::CompressedImage & msg)
  {
    set_time();
    // ROS formats look like "jpeg", "rgb8; jpeg compressed bgr8", "16UC1; png compressed" or
    // "16UC1; compressedDepth png". Single-channel 16-bit or float PNGs are depth: logged as
    // depth so the viewer decodes them to distances and colours them by range.
    const bool png = msg.format.find("png") != std::string::npos;
    const bool depth = png && (msg.format.find("16UC1") != std::string::npos ||
      msg.format.find("mono16") != std::string::npos ||
      msg.format.find("32FC1") != std::string::npos ||
      msg.format.find("compressedDepth") != std::string::npos);
    if (depth) {
      // image_transport's compressedDepth prefixes the PNG with a 12-byte header.
      const size_t skip = msg.format.find("compressedDepth") != std::string::npos ? 12 : 0;
      if (msg.data.size() <= skip) {
        return;
      }
      log_state(entity, rerun::EncodedDepthImage()
        .with_blob(rerun::components::Blob(rerun::Collection<uint8_t>::borrow(
          msg.data.data() + skip, msg.data.size() - skip)))
        .with_media_type(rerun::MediaType::png()));
      return;
    }
    // Borrowed, not copied: log() serialises synchronously before returning.
    log_state(entity, rerun::EncodedImage::from_bytes(
      rerun::Collection<uint8_t>::borrow(msg.data.data(), msg.data.size()),
      png ? rerun::MediaType::png() : rerun::MediaType::jpeg()));
  }

  void on_joint_state(const sensor_msgs::msg::JointState & msg)
  {
    if (!due(joint_entity_, joint_period_)) {
      return;
    }
    set_time();
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      rec_.log(joint_entity_ + "/" + msg.name[i], rerun::Scalars(msg.position[i]));
    }
  }

  void send_blueprint(const std::string & path)
  {
    const auto err = rec_.try_log_file_from_path(path);
    if (err.is_err()) {
      RCLCPP_ERROR(get_logger(), "Could not load blueprint %s: %s", path.c_str(), err.description.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Sent blueprint %s", path.c_str());
    }
  }

  void on_robot_description(const std_msgs::msg::String & msg)
  {
    // The importer defines the URDF's fixed joints itself, so static transforms for the
    // links they place are skipped from now on (a frame may have only one static parent).
    // A link on any other joint, such as a floating one a calibration publishes, still
    // takes its transform from /tf_static.
    std::set<std::string> links = fixed_joint_children(msg.data);
    if (!log_description(msg.data)) {
      return;
    }
    RCLCPP_INFO(get_logger(), "Logged the robot description at %s (%zu links on fixed joints)",
      robot_entity_.c_str(), links.size());

    std::vector<geometry_msgs::msg::TransformStamped> pending;
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      urdf_links_ = std::move(links);
      have_description_ = true;
      if (live_) {
        description_ = msg.data;
      }
      pending.swap(pending_static_);
    }
    for (const auto & t : pending) {
      const std::string child = frame(t.child_frame_id);
      if (!urdf_links_.count(child)) {
        log_transform(t, child, true);
      }
    }
  }

  bool log_description(const std::string & description)
  {
    // The importer picks the format from the file name and resolves package:// meshes
    // through the ROS environment.
    const std::string urdf = robot_collision_ ? description : without_collisions(description);
    const auto err = rec_.try_log_file_from_contents(
      "robot.urdf", reinterpret_cast<const std::byte *>(urdf.data()), urdf.size(),
      robot_entity_, true);
    if (err.is_err()) {
      RCLCPP_ERROR(get_logger(), "Could not log the robot description: %s", err.description.c_str());
      return false;
    }
    return true;
  }

  // One entity per child frame, so static transforms (which replace earlier static data on
  // the same entity) never overwrite each other.
  void on_tf(const tf2_msgs::msg::TFMessage & msg, bool is_static)
  {
    if (!is_static) {
      set_time();
      for (const auto & t : msg.transforms) {
        const std::string child = frame(t.child_frame_id);
        // /tf and /tf_static share one mutually exclusive callback group, so this map
        // is only ever touched by one thread at a time and needs no lock.
        if (due_in(tf_last_logged_, child, tf_period_)) {
          log_transform(t, child, false);
        }
      }
      return;
    }
    for (const auto & t : msg.transforms) {
      const std::string child = frame(t.child_frame_id);
      {
        // Until the robot description arrives it is unknown which static transforms
        // the importer will define, so hold them.
        std::lock_guard<std::mutex> lock(tf_mutex_);
        if (expect_description_ && !have_description_) {
          pending_static_.push_back(t);
          continue;
        }
        if (urdf_links_.count(child)) {
          continue;
        }
      }
      log_transform(t, child, true);
    }
  }

  void log_transform(
    const geometry_msgs::msg::TransformStamped & t, const std::string & child, bool is_static)
  {
    const auto & p = t.transform.translation;
    const auto & q = t.transform.rotation;
    auto transform = rerun::Transform3D::from_translation_rotation(
      {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)},
      rerun::Quaternion::from_xyzw(
        static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z),
        static_cast<float>(q.w)))
      .with_parent_frame(frame(t.header.frame_id))
      .with_child_frame(child);
    const std::string entity = "tf/" + child;
    if (is_static && live_) {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      static_transforms_[child] = t;
    }
    rec_.log_with_static(entity, is_static || live_, transform);
  }

  // Follow the publishers' QoS so one subscription suits both latched
  // (transient-local) and best-effort sensor topics: a stricter subscription
  // than the publisher would never match.
  rclcpp::QoS qos_matching_publishers(const std::string & topic)
  {
    rclcpp::QoS qos(10);
    const auto infos = get_publishers_info_by_topic(topic);
    bool all_reliable = true;
    bool all_transient = !infos.empty();
    for (const auto & info : infos) {
      const auto & profile = info.qos_profile();
      if (profile.reliability() == rclcpp::ReliabilityPolicy::BestEffort) {
        all_reliable = false;
      }
      if (profile.durability() != rclcpp::DurabilityPolicy::TransientLocal) {
        all_transient = false;
      }
    }
    if (all_reliable) {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    if (all_transient) {
      qos.transient_local();
    } else {
      qos.durability_volatile();
    }
    return qos;
  }

  void discover_topics()
  {
    const auto graph = get_topic_names_and_types();
    bool all_found = true;
    for (size_t i = 0; i < text_topics_.size(); ++i) {
      const auto & topic = text_topics_[i];
      if (text_subs_.count(topic)) {
        continue;
      }
      auto it = graph.find(topic);
      if (it == graph.end() || it->second.empty()) {
        all_found = false;
        continue;
      }
      const std::string entity = i < text_entities_.size() ? text_entities_[i] : topic;
      const bool as_log = !(i < text_modes_.size() && text_modes_[i] == "document");
      subscribe_text(topic, it->second.front(), entity, as_log, text_groups_[i]);
    }
    for (size_t i = 0; i < spatial_topics_.size(); ++i) {
      const auto & topic = spatial_topics_[i];
      if (spatial_subs_.count(topic)) {
        continue;
      }
      auto it = graph.find(topic);
      if (it == graph.end() || it->second.empty()) {
        all_found = false;
        continue;
      }
      const std::string entity = i < spatial_entities_.size() ? spatial_entities_[i] : topic;
      subscribe_spatial(topic, it->second.front(), entity, spatial_groups_[i]);
    }
    if (all_found) {
      discover_timer_->cancel();
    }
  }

  void subscribe_text(
    const std::string & topic, const std::string & type, const std::string & entity, bool as_log,
    rclcpp::CallbackGroup::SharedPtr group)
  {
    std::shared_ptr<MessageToYaml> renderer;
    try {
      renderer = std::make_shared<MessageToYaml>(type);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Cannot log %s (%s): %s", topic.c_str(), type.c_str(), e.what());
      text_subs_[topic] = nullptr;  // do not retry a type we cannot load
      return;
    }
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = std::move(group);
    text_subs_[topic] = create_generic_subscription(
      topic, type, qos_matching_publishers(topic),
      [this, entity, as_log, renderer](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
        // Checked before deserializing, so a dropped message costs nothing.
        if (!due(entity, text_period_)) {
          return;
        }
        const std::string text = renderer->render(*msg);
        set_time();
        if (as_log) {
          rec_.log(entity, rerun::TextLog(text));
        } else {
          // A fenced block keeps the YAML's line breaks and indentation.
          log_state(entity, rerun::TextDocument("```yaml\n" + text + "\n```")
            .with_media_type(rerun::MediaType::markdown()));
        }
      }, opts);
    RCLCPP_INFO(get_logger(), "Logging %s (%s) as text at %s", topic.c_str(), type.c_str(), entity.c_str());
  }

  // A timer in `group`, kept for the node's lifetime. The node holds callback groups
  // weakly and a timer does not own its group, so the group is kept alive here too.
  template<typename Callback>
  rclcpp::TimerBase::SharedPtr add_timer(
    std::chrono::duration<double> period, Callback callback, rclcpp::CallbackGroup::SharedPtr group,
    bool autostart = true)
  {
    auto timer = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), std::move(callback), group,
      autostart);
    std::lock_guard<std::mutex> lock(timers_mutex_);
    timers_.push_back(timer);
    timer_groups_.push_back(std::move(group));
    return timer;
  }

  // `handler` as a callback taking the message by pointer. For a latched topic (QoS
  // transient local) it also remembers the newest message and logs it again once the topic
  // has been quiet for relog_period, so a map published once stays in the server's backlog.
  // The timer shares `group` with the subscription, which is mutually exclusive, so the
  // two never run at once.
  template<typename MessageT, typename Handler>
  std::function<void(std::shared_ptr<const MessageT>)> relogging(
    const rclcpp::QoS & qos, Handler handler, const rclcpp::CallbackGroup::SharedPtr & group)
  {
    if (qos.durability() != rclcpp::DurabilityPolicy::TransientLocal ||
      relog_period_.count() <= 0.0)
    {
      return [handler](std::shared_ptr<const MessageT> msg) {handler(*msg);};
    }
    struct Latest
    {
      std::shared_ptr<const MessageT> msg;
      std::chrono::steady_clock::time_point logged;
    };
    auto latest = std::make_shared<Latest>();
    const auto period = relog_period_;
    add_timer(period, [latest, handler, period]() {
        const auto now = std::chrono::steady_clock::now();
        if (latest->msg && now - latest->logged >= period) {
          latest->logged = now;
          handler(*latest->msg);
        }
      }, group);
    return [latest, handler](std::shared_ptr<const MessageT> msg) {
             latest->msg = msg;
             latest->logged = std::chrono::steady_clock::now();
             handler(*msg);
           };
  }

  // A typed subscription in `group`, created once the topic's type is known: rmw
  // deserializes straight into the message (no serialized copy in between), and a
  // publisher in the same process hands frames over by pointer.
  template<typename MessageT, typename Handler>
  rclcpp::SubscriptionBase::SharedPtr subscribe_typed(
    const std::string & topic, const rclcpp::QoS & qos, rclcpp::CallbackGroup::SharedPtr group,
    Handler handler)
  {
    auto callback = relogging<MessageT>(qos, std::move(handler), group);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = std::move(group);
    return create_subscription<MessageT>(
      topic, qos,
      [callback](typename MessageT::ConstSharedPtr msg) {callback(msg);}, opts);
  }

  // A typed subscription logged at most once per `period` per entity.
  //
  // Over the middleware, its queue holds one message, which timers in `group` take. The
  // middleware keeps messages serialized until they are taken, so the ones that arrive
  // between takes replace each other in its queue and are never deserialized. The
  // subscription sits in a callback group no executor runs, so only the timers take from it:
  // - a message that arrives once `period` has passed since the last take is taken at
  //   once: the middleware's new-message event starts a one-shot timer;
  // - one that arrives sooner waits in the queue for a timer that fires `period` after the
  //   last take, so the newest message is taken as soon as the entity is due.
  //
  // Intra-process messages arrive by pointer and bypass the middleware's queue, so with
  // intra-process comms, and with no limit, every message reaches a callback and the
  // limit drops it there.
  template<typename MessageT, typename Handler>
  rclcpp::SubscriptionBase::SharedPtr subscribe_rate_limited(
    const std::string & topic, rclcpp::QoS qos, const std::string & entity,
    std::chrono::duration<double> period, rclcpp::CallbackGroup::SharedPtr group, Handler handler)
  {
    auto callback = relogging<MessageT>(qos, std::move(handler), group);
    rclcpp::SubscriptionOptions opts;
    if (period.count() <= 0.0 || get_node_options().use_intra_process_comms()) {
      opts.callback_group = std::move(group);
      return create_subscription<MessageT>(
        topic, qos,
        [this, entity, period, callback](typename MessageT::ConstSharedPtr msg) {
          if (due(entity, period)) {
            callback(msg);
          }
        }, opts);
    }
    opts.callback_group = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, /*automatically_add_to_executor_with_node=*/false);
    auto sub = create_subscription<MessageT>(
      topic, qos.keep_last(1), [](typename MessageT::ConstSharedPtr) {}, opts);
    struct Taker
    {
      // Reused across takes, so deserialization fills buffers that already have capacity.
      std::shared_ptr<MessageT> msg = std::make_shared<MessageT>();
      // Steady-clock nanoseconds of the last take; read by the middleware's thread.
      std::atomic<int64_t> last_take{std::numeric_limits<int64_t>::min() / 2};
      rclcpp::TimerBase::SharedPtr due_timer;
      rclcpp::TimerBase::SharedPtr arrival_timer;
    };
    const auto taker = std::make_shared<Taker>();
    const int64_t period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(period).count();
    const auto now_ns = []() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      };
    // Both timers run in `group`, which is mutually exclusive, so takes never overlap, and a
    // latched topic's relog timer never runs during a take. Timers fire late, never early,
    // so a take on the due timer always finds the period over.
    auto take = [sub, callback, period_ns, now_ns, weak = std::weak_ptr<Taker>(taker)]() {
        auto t = weak.lock();
        const int64_t now = now_ns();
        if (!t || now - t->last_take.load() < period_ns) {
          return;
        }
        rclcpp::MessageInfo info;
        if (!sub->take(*t->msg, info)) {
          return;
        }
        t->last_take.store(now);
        t->due_timer->reset();
        callback(t->msg);
      };
    taker->due_timer = add_timer(period, take, group);
    taker->arrival_timer = add_timer(std::chrono::microseconds(1),
      [take, weak = std::weak_ptr<Taker>(taker)]() {
        if (auto t = weak.lock()) {
          t->arrival_timer->cancel();
        }
        take();
      }, std::move(group), /*autostart=*/false);
    // Runs on the middleware's thread: it only starts the one-shot timer.
    sub->set_on_new_message_callback(
      [period_ns, now_ns, weak = std::weak_ptr<Taker>(taker)](size_t) {
        auto t = weak.lock();
        if (t && now_ns() - t->last_take.load() >= period_ns) {
          t->arrival_timer->reset();
        }
      });
    // Kept for the node's lifetime, like the timers.
    rate_limited_takers_.push_back(taker);
    return sub;
  }

  void subscribe_spatial(
    const std::string & topic, const std::string & type, const std::string & entity,
    rclcpp::CallbackGroup::SharedPtr group)
  {
    rclcpp::SubscriptionBase::SharedPtr sub;
    const rclcpp::QoS qos = qos_matching_publishers(topic);
    if (type == "sensor_msgs/msg/PointCloud2") {
      sub = subscribe_rate_limited<sensor_msgs::msg::PointCloud2>(
        topic, qos, entity, pointcloud_period_, group,
        [this, entity, topic](const sensor_msgs::msg::PointCloud2 & msg) {
          on_pointcloud(topic, entity, msg);
        });
    } else if (type == "nav_msgs/msg/OccupancyGrid") {
      const auto colormap = is_costmap_topic(topic, grid_map_costmap_topics_) ?
        rerun::components::Colormap::Costmap : rerun::components::Colormap::RvizMap;
      sub = subscribe_typed<nav_msgs::msg::OccupancyGrid>(
        topic, qos, group, [this, entity, topic, colormap](const nav_msgs::msg::OccupancyGrid & msg) {
          if (!due(entity, grid_map_period_)) {
            return;
          }
          const std::string in_frame = frame(msg.header.frame_id);
          if (in_frame.empty()) {
            warn_once(topic, "message without a frame_id");
            return;
          }
          set_time();
          log_state(entity, occupancy_grid_to_grid_map(msg, colormap), rerun::CoordinateFrame(in_frame));
        });
    } else if (type == "nav_msgs/msg/Path") {
      sub = subscribe_typed<nav_msgs::msg::Path>(
        topic, qos, group, [this, entity, topic](const nav_msgs::msg::Path & msg) {
          set_time();
          if (msg.poses.empty()) {
            // Planners publish an empty path to retract the previous one. Static data
            // is replaced, not cleared, so live mode logs an empty strip.
            if (live_) {
              rec_.log_static(entity, rerun::LineStrips3D::clear_fields());
            } else {
              rec_.log(entity, rerun::Clear::FLAT);
            }
            return;
          }
          const std::string in_frame = frame(msg.header.frame_id);
          if (in_frame.empty()) {
            warn_once(topic, "message without a frame_id");
            return;
          }
          log_state(entity, path_to_line_strip(msg, path_radius_), rerun::CoordinateFrame(in_frame));
        });
    } else if (type == "sensor_msgs/msg/LaserScan") {
      sub = subscribe_rate_limited<sensor_msgs::msg::LaserScan>(
        topic, qos, entity, laserscan_period_, group,
        [this, entity, topic](const sensor_msgs::msg::LaserScan & msg) {
          on_laserscan(topic, entity, msg);
        });
    } else if (type == "nav_msgs/msg/Odometry") {
      // One trail per topic; its callback group is mutually exclusive, so no lock.
      auto trail = std::make_shared<PositionTrail>(odometry_trail_length_);
      sub = subscribe_typed<nav_msgs::msg::Odometry>(
        topic, qos, group, [this, trail, entity, topic](const nav_msgs::msg::Odometry & msg) {
          on_odometry(topic, entity, msg, *trail);
        });
    } else if (type == "geometry_msgs/msg/PoseStamped") {
      sub = subscribe_typed<geometry_msgs::msg::PoseStamped>(
        topic, qos, group, [this, entity, topic](const geometry_msgs::msg::PoseStamped & msg) {
          on_pose(topic, entity, msg.header, msg.pose, nullptr);
        });
    } else if (type == "geometry_msgs/msg/PoseWithCovarianceStamped") {
      sub = subscribe_typed<geometry_msgs::msg::PoseWithCovarianceStamped>(
        topic, qos, group,
        [this, entity, topic](const geometry_msgs::msg::PoseWithCovarianceStamped & msg) {
          on_pose(topic, entity, msg.header, msg.pose.pose, &msg.pose);
        });
    } else if (type == "visualization_msgs/msg/Marker") {
      // One batch per topic; its callback group is mutually exclusive, so no lock.
      auto batch = std::make_shared<MarkerBatch>(entity);
      sub = subscribe_typed<visualization_msgs::msg::Marker>(
        topic, qos, group, [this, batch, entity, topic](const visualization_msgs::msg::Marker & msg) {
          warn_once(topic, batch->apply(msg, frame(msg.header.frame_id)));
          flush_markers(entity, *batch);
        });
    } else if (type == "visualization_msgs/msg/MarkerArray") {
      auto batch = std::make_shared<MarkerBatch>(entity);
      sub = subscribe_typed<visualization_msgs::msg::MarkerArray>(
        topic, qos, group,
        [this, batch, entity, topic](const visualization_msgs::msg::MarkerArray & msg) {
          for (const auto & marker : msg.markers) {
            warn_once(topic, batch->apply(marker, frame(marker.header.frame_id)));
          }
          flush_markers(entity, *batch);
        });
    } else {
      RCLCPP_WARN(get_logger(), "Cannot show %s: no spatial conversion for %s", topic.c_str(),
        type.c_str());
      spatial_subs_[topic] = nullptr;  // do not retry a type we cannot convert
      return;
    }
    spatial_subs_[topic] = std::move(sub);
    RCLCPP_INFO(get_logger(), "Logging %s (%s) at %s", topic.c_str(), type.c_str(), entity.c_str());
  }

  // Every marker is recorded by apply(); the batch is logged, whole, at most at
  // marker_rate_hz. What a skipped flush leaves out goes with the next one.
  void flush_markers(const std::string & entity, MarkerBatch & batch)
  {
    if (!due(entity, marker_period_)) {
      return;
    }
    set_time();
    batch.flush(rec_);
  }

  void on_pointcloud(
    const std::string & topic, const std::string & entity, const sensor_msgs::msg::PointCloud2 & msg)
  {
    const std::string in_frame = frame(msg.header.frame_id);
    if (in_frame.empty()) {
      warn_once(topic, "message without a frame_id");
      return;
    }
    auto cloud = pointcloud_to_points(msg, pointcloud_stride_, pointcloud_max_points_);
    set_time();
    auto points = rerun::Points3D(std::move(cloud.positions));
    if (!cloud.colors.empty()) {
      points = std::move(points).with_colors(std::move(cloud.colors));
    }
    log_state(entity, points, rerun::CoordinateFrame(in_frame));
  }

  void on_laserscan(
    const std::string & topic, const std::string & entity, const sensor_msgs::msg::LaserScan & msg)
  {
    const std::string in_frame = frame(msg.header.frame_id);
    if (in_frame.empty()) {
      warn_once(topic, "message without a frame_id");
      return;
    }
    auto points = laserscan_to_points(msg);
    set_time();
    log_state(entity, rerun::Points3D(std::move(points)), rerun::CoordinateFrame(in_frame));
  }

  // The pose of the odometry child frame as an arrow in the odometry frame, and the
  // recent positions as a trail under `entity`/trail.
  void on_odometry(
    const std::string & topic, const std::string & entity, const nav_msgs::msg::Odometry & msg,
    PositionTrail & trail)
  {
    if (!due(entity, odometry_period_)) {
      return;
    }
    const std::string in_frame = frame(msg.header.frame_id);
    if (in_frame.empty()) {
      warn_once(topic, "message without a frame_id");
      return;
    }
    set_time();
    const rerun::CoordinateFrame coordinate_frame(in_frame);
    log_state(entity, pose_to_arrow(msg.pose.pose, pose_arrow_length_, pose_arrow_radius_),
      coordinate_frame);
    trail.add(in_frame, msg.pose.pose.position);
    if (trail.size() >= 2) {
      log_state(entity + "/trail", trail.strip(path_radius_), coordinate_frame);
    }
  }

  // An arrow at the pose and, when the message carries a covariance, the sigma
  // contour of its x/y position uncertainty under `entity`/covariance.
  void on_pose(
    const std::string & topic, const std::string & entity, const std_msgs::msg::Header & header,
    const geometry_msgs::msg::Pose & pose,
    const geometry_msgs::msg::PoseWithCovariance * with_covariance)
  {
    const std::string in_frame = frame(header.frame_id);
    if (in_frame.empty()) {
      warn_once(topic, "message without a frame_id");
      return;
    }
    set_time();
    const rerun::CoordinateFrame coordinate_frame(in_frame);
    log_state(entity, pose_to_arrow(pose, pose_arrow_length_, pose_arrow_radius_), coordinate_frame);
    if (with_covariance == nullptr) {
      return;
    }
    auto ellipsoid = covariance_to_ellipsoid(
      *with_covariance, covariance_sigma_, pose_arrow_radius_);
    if (!ellipsoid) {
      warn_once(topic, "covariance is not finite");
      return;
    }
    log_state(entity + "/covariance", *ellipsoid, coordinate_frame);
  }

  // camera_xyz names what the camera frame's x, y and z axes point at, one
  // letter each out of U/D/R/L/F/B (up, down, right, left, forward, back).
  rerun::components::ViewCoordinates camera_axes()
  {
    using rerun::encodings::ViewDir;
    static const std::unordered_map<char, ViewDir> letters = {
      {'U', ViewDir::Up}, {'D', ViewDir::Down}, {'R', ViewDir::Right},
      {'L', ViewDir::Left}, {'F', ViewDir::Forward}, {'B', ViewDir::Back}};
    std::array<ViewDir, 3> axes{ViewDir::Right, ViewDir::Down, ViewDir::Forward};
    bool valid = camera_xyz_.size() == 3;
    for (size_t i = 0; valid && i < 3; ++i) {
      auto it = letters.find(static_cast<char>(std::toupper(camera_xyz_[i])));
      valid = it != letters.end();
      if (valid) {
        axes[i] = it->second;
      }
    }
    if (!valid) {
      RCLCPP_WARN_ONCE(get_logger(), "Unknown camera_xyz '%s', using RDF", camera_xyz_.c_str());
      return rerun::components::ViewCoordinates::RDF;
    }
    return rerun::components::ViewCoordinates(axes[0], axes[1], axes[2]);
  }

  // Marker streams repeat the same problem every message; report each topic once.
  void warn_once(const std::string & topic, const std::string & warning)
  {
    if (warning.empty()) {
      return;
    }
    std::lock_guard<std::mutex> lock(warned_mutex_);
    if (warned_.insert(topic).second) {
      RCLCPP_WARN(get_logger(), "%s: %s", topic.c_str(), warning.c_str());
    }
  }

  rerun::RecordingStream rec_;
  std::vector<std::string> text_topics_;
  std::vector<std::string> text_entities_;
  std::vector<std::string> text_modes_;
  std::vector<std::string> spatial_topics_;
  std::vector<std::string> grid_map_costmap_topics_;
  std::vector<std::string> spatial_entities_;
  rclcpp::TimerBase::SharedPtr discover_timer_;
  std::unordered_map<std::string, rclcpp::GenericSubscription::SharedPtr> text_subs_;
  std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr> spatial_subs_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> text_groups_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> spatial_groups_;
  std::string rrd_path_;
  std::chrono::duration<double> image_period_{0.2};
  std::chrono::duration<double> pointcloud_period_{0.2};
  std::chrono::duration<double> laserscan_period_{0.2};
  std::chrono::duration<double> odometry_period_{0.1};
  std::chrono::duration<double> tf_period_{0.0};
  std::chrono::duration<double> joint_period_{0.0};
  std::chrono::duration<double> grid_map_period_{0.0};
  std::chrono::duration<double> marker_period_{0.0};
  std::chrono::duration<double> text_period_{0.0};
  std::chrono::duration<double> relog_period_{10.0};
  bool live_{false};
  uint32_t image_max_width_{640};
  size_t pointcloud_stride_{1};
  size_t pointcloud_max_points_{100000};
  size_t odometry_trail_length_{500};
  float pose_arrow_length_{0.5f};
  float pose_arrow_radius_{0.02f};
  double covariance_sigma_{2.0};
  float path_radius_{0.05f};
  std::string tf_frame_prefix_;
  std::string default_frame_;
  std::string camera_xyz_;
  std::string joint_entity_;
  std::string robot_entity_;

  std::mutex tf_mutex_;
  bool expect_description_{false};
  bool have_description_{false};
  // Kept in live mode, to log again for viewers that connect later.
  std::string description_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> static_transforms_;
  std::set<std::string> urdf_links_;
  bool robot_collision_ = false;
  std::vector<geometry_msgs::msg::TransformStamped> pending_static_;
  LastLogged tf_last_logged_;

  std::mutex rate_mutex_;
  LastLogged last_logged_;

  std::mutex warned_mutex_;
  std::set<std::string> warned_;

  std::mutex pinhole_mutex_;
  std::unordered_map<std::string,
    std::pair<std::tuple<float, float, float, float, float, float, std::string>,
    std::chrono::steady_clock::time_point>> pinholes_;

  std::vector<std::shared_ptr<void>> rate_limited_takers_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> image_subs_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> compressed_subs_;
  std::mutex timers_mutex_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> timer_groups_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> camera_info_subs_;
  std::set<std::string> raw_image_entities_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
};

std::shared_ptr<rclcpp::Node> make_rerun_bridge(const rclcpp::NodeOptions & options)
{
  return std::make_shared<RerunBridge>(options);
}

}  // namespace rerun_ros_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(rerun_ros_bridge::RerunBridge)
