// Copyright 2025 PAL Robotics, S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>

#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
#include <ament_index_cpp/get_package_share_path.hpp>
#define REMAP_SHARE_DIR(pkg) ament_index_cpp::get_package_share_path(pkg).string()
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#define REMAP_SHARE_DIR(pkg) ament_index_cpp::get_package_share_directory(pkg)
#endif
#include <rclcpp/version.h>

#include "remap_plugin_objects/plugin_objects.hpp"

namespace remap
{
namespace plugins
{
PluginObjects::PluginObjects()
: SemanticPlugin() {}

PluginObjects::PluginObjects(
  std::shared_ptr<map_handler::SemanticMapHandler> & semantic_map,
  std::shared_ptr<remap::regions_register::RegionsRegister> & regions_register)
: SemanticPlugin(semantic_map, regions_register),
  camera_info_initialized_(false) {}

PluginObjects::~PluginObjects()
{
  timer_.reset();
  semantic_map_.reset();
  regions_register_.reset();
}

void PluginObjects::initialize()
{
  auto descriptor = rcl_interfaces::msg::ParameterDescriptor{};
  descriptor.description =
    "Seconds without a detection after which an object is forgotten";
  node_ptr_->declare_parameter("plugin/objects/forget_after", 1.0, descriptor);
  forget_after_ = node_ptr_->get_parameter("plugin/objects/forget_after").as_double();

  descriptor.description =
    "Path to the YAML map of detector labels to ontology classes "
    "(empty: no map, every label gets an oro: CamelCase class)";
  std::string default_class_map;
  try {
    default_class_map = REMAP_SHARE_DIR("remap_plugin_objects") + "/config/class_map.yaml";
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      node_ptr_->get_logger(), "No default class map: %s", e.what());
  }
  node_ptr_->declare_parameter("plugin/objects/class_map", default_class_map, descriptor);
  const auto class_map_path =
    node_ptr_->get_parameter("plugin/objects/class_map").as_string();
  if (!class_map_path.empty()) {
    try {
      class_map_.loadFile(class_map_path);
      RCLCPP_INFO(
        node_ptr_->get_logger(), "Loaded %zu label -> class entries from %s",
        class_map_.size(), class_map_path.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        node_ptr_->get_logger(), "Could not load the class map: %s", e.what());
    }
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_ptr_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  camera_info_sub_ = node_ptr_->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/depth_registered/camera_info",
    rclcpp::SensorDataQoS(),
    std::bind(&PluginObjects::cameraInfoCallback, this, std::placeholders::_1));
  // message_filters takes an rclcpp::QoS since Kilted, an rmw_qos_profile_t before
#if RCLCPP_VERSION_MAJOR >= 29
  const auto sensor_qos = rclcpp::SensorDataQoS();
#else
  const auto sensor_qos = rmw_qos_profile_sensor_data;
#endif
  depth_image_sub_.subscribe(
    node_ptr_,
    "/depth_registered/image_rect",
    sensor_qos);
  segmentation_sub_.subscribe(
    node_ptr_,
    "/world/objects/detections",
    sensor_qos);
  depth_seg_sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(10),
    depth_image_sub_,
    segmentation_sub_);
  depth_seg_sync_->registerCallback(&PluginObjects::depthSegmentationCallback, this);
}

std::string PluginObjects::classOf(const std::string & label)
{
  bool first_unknown = false;
  auto cls = class_map_.lookup(label, &first_unknown);
  if (first_unknown) {
    RCLCPP_WARN(
      node_ptr_->get_logger(), "Label '%s' is not in the class map: using %s",
      label.c_str(), cls.c_str());
  }
  return cls;
}

void PluginObjects::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::SharedPtr camera_info)
{
  // Storing intrinsics and other camera parameters
  if (!camera_info_initialized_) {
    camera_optical_frame_ = camera_info->header.frame_id;
    fx_ = camera_info->k[0];
    fy_ = camera_info->k[4];
    cx_ = camera_info->k[2];
    cy_ = camera_info->k[5];

    camera_info_initialized_ = true;
    RCLCPP_INFO(node_ptr_->get_logger(), "Camera info initialized");
  } else {
    camera_info_sub_.reset();
  }
}

void PluginObjects::depthSegmentationCallback(
  const sensor_msgs::msg::Image::SharedPtr depth_image,
  const segmentation_msgs::msg::SegmentationArray::SharedPtr segmentation_array)
{
  if (!camera_info_initialized_) {
    RCLCPP_WARN(node_ptr_->get_logger(), "Camera info not initialized yet");
    return;
  }

  bool depth_in_meters = false;

  if (depth_image->encoding != "16UC1") {
    depth_in_meters = true;
  }

  // The camera pose when the image was taken: with the latest pose instead,
  // a moving camera smears the objects along its motion (their boxes grow).
  // Waits a little for the TF to catch up with the image; drops the frame
  // if it does not.
  geometry_msgs::msg::TransformStamped transform_stamped;
  try {
    transform_stamped = tf_buffer_->lookupTransform(
      "map", camera_optical_frame_, rclcpp::Time(depth_image->header.stamp),
      rclcpp::Duration::from_seconds(0.1));
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_ptr_->get_logger(), *node_ptr_->get_clock(), 5000,
      "No camera pose at the image's stamp, skipping the frame: %s", ex.what());
    return;
  }

  // here we lock the objects mutex; this way we ensure that
  // the grid processing can happen correctly
  std::lock_guard<std::mutex> lock(objects_mutex_);
  std::vector<std::string> new_facts;
  std::vector<std::string> old_facts;
  int i;
  for (i = 0; i < static_cast<int>(segmentation_array->detections.detections.size()); i++) {
    const auto & detection = segmentation_array->detections.detections[i];
    if (detection.results[0].hypothesis.class_id == "person") {
      continue;
    }
    const auto & mask = segmentation_array->masks[i];
    // We generate a Rect object equivalent to the bounding box of the segmentation mask
    auto roi_width = mask.width;
    auto roi_height = mask.height;
    auto roi_x = detection.bbox.center.position.x - roi_width / 2;
    auto roi_y = detection.bbox.center.position.y - roi_height / 2;
    cv::Rect mask_box(roi_x, roi_y, roi_width, roi_height);
    cv::Rect box_max(0, 0, depth_image->width, depth_image->height);
    mask_box &= box_max;                             // Ensuring that the mask roi fits the image

    auto cv_mask = cv_bridge::toCvCopy(mask, "mono8")->image;

    cv::Mat eroded_mask;
    cv::Mat erosion_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
    cv::erode(cv_mask, eroded_mask, erosion_kernel, cv::Point(-1, -1), 5);

    cv::Mat cv_scaled_mask;
    eroded_mask.convertTo(cv_scaled_mask, CV_8U, 255);
    auto cv_depth_image = cv_bridge::toCvCopy(depth_image, depth_image->encoding)->image;
    auto depth_roi = cv_depth_image(mask_box);
    cv::Mat masked_depth;
    depth_roi.copyTo(masked_depth, cv_scaled_mask);

    std::vector<pcl::PointXYZ> points;
    std::vector<pcl::PointXYZ> rotated_points;

    for (int v = 0; v < masked_depth.rows; ++v) {
      for (int u = 0; u < masked_depth.cols; ++u) {
        // 32FC1 depth is in metres, 16UC1 in millimetres
        float Z = (depth_in_meters) ?
          masked_depth.at<float>(v, u) :
          masked_depth.at<uint16_t>(v, u) * 0.001f;

        // Skip invalid depth value
        if (!(Z > 0.0f) || !std::isfinite(Z)) {continue;}

        // Compute 3D coordinates
        float X = (u + roi_x - cx_) * Z / fx_;
        float Y = (v + roi_y - cy_) * Z / fy_;

        // Add the point to the cloud
        // this instruction needs to be updated with the actual transform
        points.push_back(pcl::PointXYZ(X, Y, Z));
      }
    }

    transformPointCloud(points, rotated_points, transform_stamped);

    std::string object_id = detection.id;                          // we assume tracking is in place
    // here we check if it's a new object or not
    auto entities_objects_it = entities_objects_.find(object_id);
    if (entities_objects_it == entities_objects_.end()) {
      // This is the first time we see this object;
      // we create a new entity
      // the entity type is the ontology class: it is used both to add and
      // to remove the rdf:type fact
      const auto object_class = classOf(detection.results[0].hypothesis.class_id);
      entities_objects_[object_id] = remap::entity::Entity(
        object_id, object_class,
        node_ptr_->get_clock()->now().seconds());
      entities_objects_[object_id].updateRemove_f(
        std::bind(
          &remap::map_handler::SemanticMapHandler::removeRegion,
          std::ref(*semantic_map_), std::placeholders::_1, std::ref(*regions_register_)));
      entities_objects_[object_id].update_f(
        std::bind(
          &remap::map_handler::SemanticMapHandler::insertSemanticPoints,
          std::ref(*semantic_map_), rotated_points, std::placeholders::_1,
          std::ref(*regions_register_)));
      new_facts.push_back(object_id + " rdf:type " + object_class);
    } else {
      // We update the time of the entity
      entities_objects_it->second.update_f(
        std::bind(
          &remap::map_handler::SemanticMapHandler::insertSemanticPoints,
          std::ref(*semantic_map_), rotated_points, std::placeholders::_1,
          std::ref(*regions_register_)));
      entities_objects_it->second.updateTime(node_ptr_->get_clock()->now().seconds());
    }
  }
  if (new_facts.size() > 0) {
    this->revisePushFacts(new_facts);
  }
}

void PluginObjects::run()
{
  std::lock_guard<std::mutex> lock(objects_mutex_);
  std::vector<std::string> entities_to_remove;
  for (auto & entity : entities_objects_) {
    entity.second.remove();
    if (!entity.second.checkTime(node_ptr_->get_clock()->now().seconds(), forget_after_)) {
      // entities_to_remove.push_back(entity.first + "rdf:type " + entity.second.getEntityType());
      entities_to_remove.push_back(entity.first);
    } else {
      entity.second.map();
    }
  }

  std::vector<std::string> old_facts;
  for (const auto & entity : entities_to_remove) {
    old_facts.push_back(entity + " rdf:type " + entities_objects_[entity].getEntityType());
    entities_objects_.erase(entity);
  }

  if (old_facts.size() > 0) {
    this->reviseRemoveFacts(old_facts);
  }
}

void PluginObjects::storeEntitiesRelationships(
  std::map<std::string, std::map<std::string,
  std::string>> relationships_matrix)
{
  relationships_.clear();
  for (const auto & relationship : relationships_matrix) {
    auto subject = relationship.first;
    if (entities_objects_.find(subject) != entities_objects_.end()) {
      std::string object;
      for (const auto & matrix_elem : relationship.second) {
        object = matrix_elem.first;
        // We check whether the subject of the triple is a detected object
        if (entities_objects_.find(object) != entities_objects_.end()) {
          // The subject is actually an object detected by this plugin
          // We now iterate over the "row" of the matrix
          auto predicate = matrix_elem.second;
          if (predicate == "aboveTouching") {
            predicate = "isOn";
          } else {
            continue;
          }
          std::string fact = subject + " " + predicate + " " + object;
          // If the relationships wasn't already stored, we store it
          if (std::find(
              relationships_.begin(), relationships_.end(),
              fact) == relationships_.end())
          {
            relationships_.push_back(fact);
          }
        }
      }
    }
  }

  for (const auto & relationship : relationships_) {
    // We check: if the relationship wans't already there, then we push it to the kb
    if (std::find(
        old_relationships_.begin(), old_relationships_.end(),
        relationship) == old_relationships_.end())
    {
      this->pushFact(relationship);
    }
  }

  for (const auto & old_relationship : old_relationships_) {
    // We check: if the relationship is no more there, then we remove it from the kb
    if (std::find(
        relationships_.begin(), relationships_.end(),
        old_relationship) == relationships_.end())
    {
      this->removeFact(old_relationship);
    }
  }

  old_relationships_ = relationships_;
}

void PluginObjects::transformPointCloud(
  const std::vector<pcl::PointXYZ> & input_points,
  std::vector<pcl::PointXYZ> & output_points,
  const geometry_msgs::msg::TransformStamped & transform_stamped)
{
  Eigen::Affine3f eigen_transform;
  tf2::Transform tf2_transform;
  tf2::fromMsg(transform_stamped.transform, tf2_transform);

  eigen_transform = Eigen::Affine3f::Identity();
  eigen_transform.translation() << tf2_transform.getOrigin().x(),
    tf2_transform.getOrigin().y(),
    tf2_transform.getOrigin().z();
  eigen_transform.rotate(
    Eigen::Quaternionf(
      tf2_transform.getRotation().w(),
      tf2_transform.getRotation().x(),
      tf2_transform.getRotation().y(),
      tf2_transform.getRotation().z()));

  output_points.resize(input_points.size());
  for (size_t i = 0; i < input_points.size(); ++i) {
    output_points[i] = pcl::transformPoint(input_points[i], eigen_transform);
  }
}
}  // namespace plugins
}  // namespace remap

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(remap::plugins::PluginObjects, remap::plugins::PluginBase)
