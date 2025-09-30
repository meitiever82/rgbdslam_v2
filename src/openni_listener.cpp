/* This file is part of RGBDSLAM.
 * 
 * RGBDSLAM is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 * 
 * RGBDSLAM is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with RGBDSLAM.  If not, see <http://www.gnu.org/licenses/>.
 */


#ifdef HEMACLOUDS
#define PCL_NO_PRECOMPILE
#endif
#include "parameter_server.h"
//Documentation see header file
#include "pcl/conversions.h"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/distances.h>
#include <pcl/io/io.h>
#include <pcl/io/impl/pcd_io.hpp>
//#include "pcl/common/transform.h"
#include <tf2_eigen/tf2_eigen.hpp>
#include "openni_listener.h"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <iostream>
#include <sstream>
#include <algorithm> // std::min
#include <string>
#include <opencv2/core.hpp>
//#include <ctime>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <Eigen/Core>
#include "node.h"
#include "misc.h"
#include "features.h"
//#include <image_geometry/pinhole_camera_model.h>
//#include "pcl/ros/for_each_type.h"

//For rosbag reading
#include <rosbag2_cpp/reader.hpp>
#include <boost/foreach.hpp>


#include "scoped_timer.h"
//for comparison with ground truth from movable cameras on robots
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

typedef message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_type;
typedef message_filters::Subscriber<sensor_msgs::msg::CameraInfo> cinfo_sub_type;
typedef message_filters::Subscriber<sensor_msgs::msg::PointCloud2> pc_sub_type;
typedef message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_type;


///Helper for loadBag to circumvent ugly pointer mess if using tflistener
///by sending out tf messages instead of directly adding it to the "Buffer"
///base class of TransformListener
void addTFMessageDirectlyToTransformer(tf2_msgs::msg::TFMessage::ConstSharedPtr msg, tf2_ros::Buffer* buffer)
{
  for (size_t i = 0; i < msg->transforms.size(); i++)
  {
    if(msg->transforms[i].header.frame_id == "/world"
       || msg->transforms[i].header.frame_id == "/kinect")
    {
      continue;//HACK for non-tree tf-graph of rgbd_benchmark
    }

    try
    {
      buffer->setTransform(msg->transforms[i], "bagfile", false);
      RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Set transform from %s to %s with timestamp %f",
               msg->transforms[i].header.frame_id.c_str(),
               msg->transforms[i].child_frame_id.c_str(),
               rclcpp::Time(msg->transforms[i].header.stamp).seconds());
    }
    catch (tf2::TransformException& ex)
    {
      RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "Failure to set received transform from %s to %s with error: %s",
                   msg->transforms[i].child_frame_id.c_str(), msg->transforms[i].header.frame_id.c_str(), ex.what());
    }
  }
}


void OpenNIListener::visualize_images(cv::Mat visual_image, cv::Mat depth_image){
  if(ParameterServer::instance()->get<bool>("visualize_mono_depth_overlay")){
    cv::Mat visual_edges = cv::Mat( visual_image.rows, visual_image.cols, CV_8UC1); 
    cv::Mat depth_edges  = cv::Mat( depth_image.rows, depth_image.cols, CV_8UC1); 
    overlay_edges(visual_image, depth_image, visual_edges, depth_edges);
    Q_EMIT newDepthImage(cvMat2QImage(depth_image,depth_image, depth_image+visual_edges, 1)); //show registration by edge overlay
    cv::Mat monochrome; 
    if(visual_image.type() != CV_8UC1) {
      monochrome = cv::Mat( visual_image.rows, visual_image.cols, CV_8UC1); 
      cv::cvtColor(visual_image, monochrome, CV_RGB2GRAY);
    } else {
      monochrome = visual_image; 
    }
    Q_EMIT newVisualImage(cvMat2QImage(monochrome, monochrome + depth_edges, monochrome, 0)); //visual_idx=0
  } else { // No overlay
    Q_EMIT newVisualImage(cvMat2QImage(visual_image, 0)); //visual_idx=0
    Q_EMIT newDepthImage(cvMat2QImage(depth_image, 1)); 
  }
}


OpenNIListener::OpenNIListener(GraphManager* graph_mgr, rclcpp::Node::SharedPtr node)
: graph_mgr_(graph_mgr),
  node_(node),
  stereo_sync_(NULL), kinect_sync_(NULL), no_cloud_sync_(NULL),
  visua_sub_(NULL), depth_sub_(NULL), cloud_sub_(NULL),
  depth_mono8_img_(cv::Mat()),
  pause_(ParameterServer::instance()->get<bool>("start_paused")),
  getOneFrame_(false),
  first_frame_(true),
  data_id_(0),
  num_processed_(0),
  image_encoding_("rgb8")
{
  ParameterServer* ps = ParameterServer::instance();
  if(ps->get<bool>("encoding_bgr")){
    image_encoding_ = "bgr8";//used in conversion to qimage. exact value does not matter, just not rgb8
  }
  detector_.reset(createDetector(ps->get<std::string>("feature_detector_type")));

  extractor_ = createDescriptorExtractor(ps->get<std::string>("feature_extractor_type"));

  // Initialize TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tflistener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);

  setupSubscribers();
}




void OpenNIListener::setupSubscribers(){
  ParameterServer* ps = ParameterServer::instance();
  int q = ps->get<int>("subscriber_queue_size");

  std::string bagfile_name = ps->get<std::string>("bagfile_name");
  if(bagfile_name.empty()){
    std::string visua_tpc = ps->get<std::string>("topic_image_mono");
    std::string depth_tpc = ps->get<std::string>("topic_image_depth");
    std::string cinfo_tpc = ps->get<std::string>("camera_info_topic");
    std::string cloud_tpc = ps->get<std::string>("topic_points");
    std::string widev_tpc = ps->get<std::string>("wide_topic");
    std::string widec_tpc = ps->get<std::string>("wide_cloud_topic");

    rclcpp::QoS qos(q);

    //All information from Kinect
    if(!visua_tpc.empty() && !depth_tpc.empty() && !cloud_tpc.empty())
    {
        visua_sub_ = new image_sub_type(node_, visua_tpc, qos.get_rmw_qos_profile());
        depth_sub_ = new image_sub_type(node_, depth_tpc, qos.get_rmw_qos_profile());
        cloud_sub_ = new pc_sub_type(node_, cloud_tpc, qos.get_rmw_qos_profile());
        kinect_sync_ = new message_filters::Synchronizer<KinectSyncPolicy>(KinectSyncPolicy(q),  *visua_sub_, *depth_sub_, *cloud_sub_);
        kinect_sync_->registerCallback(std::bind(&OpenNIListener::kinectCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Listening to " << visua_tpc << ", " << depth_tpc << " and " << cloud_tpc);
    }
    //No cloud, but visual image and depth
    else if(!visua_tpc.empty() && !depth_tpc.empty() && !cinfo_tpc.empty() && cloud_tpc.empty())
    {
        visua_sub_ = new image_sub_type(node_, visua_tpc, qos.get_rmw_qos_profile());
        depth_sub_ = new image_sub_type(node_, depth_tpc, qos.get_rmw_qos_profile());
        cinfo_sub_ = new cinfo_sub_type(node_, cinfo_tpc, qos.get_rmw_qos_profile());
        no_cloud_sync_ = new message_filters::Synchronizer<NoCloudSyncPolicy>(NoCloudSyncPolicy(q),  *visua_sub_, *depth_sub_, *cinfo_sub_);
        // Set max interval duration (slop) to 1.0 second to handle timestamp differences
        no_cloud_sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(1.0));
        no_cloud_sync_->registerCallback(std::bind(&OpenNIListener::noCloudCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Listening to " << visua_tpc << " and " << depth_tpc);
    }

    //All information from stereo
    if(!widec_tpc.empty() && !widev_tpc.empty())
    {
      visua_sub_ = new image_sub_type(node_, widev_tpc, qos.get_rmw_qos_profile());
      cloud_sub_ = new pc_sub_type(node_, widec_tpc, qos.get_rmw_qos_profile());
      stereo_sync_ = new message_filters::Synchronizer<StereoSyncPolicy>(StereoSyncPolicy(q), *visua_sub_, *cloud_sub_);
      stereo_sync_->registerCallback(std::bind(&OpenNIListener::stereoCallback, this, std::placeholders::_1, std::placeholders::_2));
      RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Listening to " << widev_tpc << " and " << widec_tpc);
    }
    if(ps->get<bool>("use_robot_odom")){
      odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        ps->get<std::string>("odometry_tpc"), qos,
        std::bind(&OpenNIListener::odomCallback, this, std::placeholders::_1));
      RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Listening to odometry on " << ps->get<std::string>("odometry_tpc"));
    }
  }
  else {
    RCLCPP_WARN(rclcpp::get_logger("rgbdslam"), "RGBDSLAM loads a bagfile - therefore doesn't subscribe to topics.");
  }
}

static std::vector<std::string> createTopicsVector(const std::string& visua_tpc,
                                                   const std::string& depth_tpc,
                                                   const std::string& points_tpc,
                                                   const std::string& cinfo_tpc,
                                                   const std::string& odom_tpc,
                                                   const std::string& tf_tpc)
{
  // Image topics to load for bagfiles
  std::vector<std::string> topics;
  topics.push_back(visua_tpc);
  topics.push_back(depth_tpc);
  if(points_tpc.empty()){
    topics.push_back(cinfo_tpc);
  } else {
    topics.push_back(points_tpc);
  }
  topics.push_back(tf_tpc);
  if(ParameterServer::instance()->get<bool>("use_robot_odom")){
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Using odometry on topic " << odom_tpc);
    topics.push_back(odom_tpc);
  }
  return topics;
} 

void OpenNIListener::processBagfile(std::string filename,
                                    const std::string& visua_tpc,
                                    const std::string& depth_tpc,
                                    const std::string& points_tpc,
                                    const std::string& cinfo_tpc,
                                    const std::string& odom_tpc,
                                    const std::string& tf_tpc)
{
  RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "processBagfile() not implemented - requires rosbag2 migration");
  return;
}
void OpenNIListener::loadBagFakeSubscriberSetup(const std::string& visua_tpc,
                                                const std::string& depth_tpc,
                                                const std::string& points_tpc,
                                                const std::string& cinfo_tpc,
                                                const std::string& odom_tpc,
                                                const std::string& tf_tpc)
{
  RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "loadBagFakeSubscriberSetup() not implemented - requires rosbag2 migration");
  return;
}


//! Load data from bag file
/**This function reads the sensor input from a bagfile specified in the parameter bagfile_name.
 * It is meant for offline processing of each frame */
void OpenNIListener::loadBag(std::string filename)
{
  RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "ROS bag file loading is not yet supported in ROS 2. Requires rosbag2 migration.");
  RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "Requested file: %s", filename.c_str());
  // TODO: Migrate to rosbag2 API
  return;
}

void OpenNIListener::loadBagFileFromGUI(QString file)
{
    QtConcurrent::run(this, &OpenNIListener::loadBag, file.toStdString());
}


//! Callback for the robot odometry
void OpenNIListener::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg){
  // Convert Pose to Transform
  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header = odom_msg->header;
  transform_stamped.child_frame_id = odom_msg->child_frame_id;
  transform_stamped.transform.translation.x = odom_msg->pose.pose.position.x;
  transform_stamped.transform.translation.y = odom_msg->pose.pose.position.y;
  transform_stamped.transform.translation.z = odom_msg->pose.pose.position.z;
  transform_stamped.transform.rotation = odom_msg->pose.pose.orientation;

  printTransform("Odometry Transformation", transform_stamped);
  // In ROS 2, tf2 buffer handles this differently
  //Is done now after creation of Node
	//graph_mgr_->addOdometry(odom_msg->header.stamp,tflistener_);
}


// Destructor
OpenNIListener::~OpenNIListener(){
  // TF listener is managed by shared_ptr, no need to delete
}

// Stereo callback
void OpenNIListener::stereoCallback(const sensor_msgs::msg::Image::ConstSharedPtr& visual_img_msg,
                                    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& point_cloud)
{
    ScopedTimer s(__FUNCTION__);
    RCLCPP_INFO(rclcpp::get_logger("rgbdslam"), "Received data from stereo cam");
    RCLCPP_WARN_ONCE(rclcpp::get_logger("rgbdslam"), "First RGBD-Data Received");
    ParameterServer* ps = ParameterServer::instance();
    if(++data_id_ < ps->get<int>("skip_first_n_frames")
       || data_id_ % ps->get<int>("data_skip_step") != 0){
      static rclcpp::Clock throttle_clock(RCL_ROS_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("rgbdslam"), throttle_clock, 1000, "Skipping Frame %i because of data_skip_step setting", data_id_);
      if(ps->get<bool>("use_gui")){//Show the image, even if not using it
        cv::Mat visual_img =  cv_bridge::toCvCopy(visual_img_msg)->image;
        Q_EMIT newVisualImage(cvMat2QImage(visual_img, 0)); //visual_idx=0
      }
      return;
    }

    //calculate depthMask
    pointcloud_type::Ptr pc_col(new pointcloud_type());//will belong to node
    pcl::fromROSMsg(*point_cloud,*pc_col);
    cv::Mat_<uchar> depth_img(visual_img_msg->height, visual_img_msg->width);

    //calculate depthMask
    float value;
    for(unsigned int y = 0; y < depth_img.rows; y++){
        for(unsigned int x = 0; x < depth_img.cols; x++){
            value = pc_col->at(x,y).z;
            if(value != value){//isnan
                depth_img.at<uchar>(y,x) = 0;
            }else{
                depth_img.at<uchar>(y,x) = static_cast<uchar>(value*50.0); //Full white at ~5 meter
            }
        }
    }

    //Get images into OpenCV format
    cv::Mat visual_img =  cv_bridge::toCvCopy(visual_img_msg, "mono8")->image;
    if(visual_img.rows != depth_img.rows ||
       visual_img.cols != depth_img.cols ||
       point_cloud->width != (uint32_t) visual_img.cols ||
       point_cloud->height != (uint32_t) visual_img.rows){
      RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "PointCloud, depth and visual image differ in size! Ignoring Data");
      return;
    }

    cameraCallback(visual_img, pc_col, depth_img);
}

// Kinect callback
void OpenNIListener::kinectCallback(const sensor_msgs::msg::Image::ConstSharedPtr& visual_img_msg,
                                    const sensor_msgs::msg::Image::ConstSharedPtr& depth_img_msg,
                                    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& point_cloud)
{
  ScopedTimer s(__FUNCTION__);
  RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Received data from kinect");
  RCLCPP_WARN_ONCE(rclcpp::get_logger("rgbdslam"), "First RGBD-Data Received");
  ParameterServer* ps = ParameterServer::instance();

  if(++data_id_ < ps->get<int>("skip_first_n_frames")
     || data_id_ % ps->get<int>("data_skip_step") != 0)
  {
    static rclcpp::Clock throttle_clock(RCL_ROS_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("rgbdslam"), throttle_clock, 1000, "Skipping Frame %i because of data_skip_step setting", data_id_);
    return;
  }

  //Get images into OpenCV format
  cv::Mat depth_float_img = cv_bridge::toCvCopy(depth_img_msg)->image;
  cv::Mat visual_img =  cv_bridge::toCvCopy(visual_img_msg)->image;
  if(visual_img.rows != depth_float_img.rows ||
     visual_img.cols != depth_float_img.cols ||
     point_cloud->width != (uint32_t) visual_img.cols ||
     point_cloud->height != (uint32_t) visual_img.rows){
    RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "PointCloud, depth and visual image differ in size! Ignoring Data");
    return;
  }
  image_encoding_ = visual_img_msg->encoding;
  depthToCV8UC1(depth_float_img, depth_mono8_img_); //float can't be visualized or used as mask in float format

  if(asyncFrameDrop(depth_img_msg->header.stamp, visual_img_msg->header.stamp))
    return;

  if(pause_ && !getOneFrame_){
    if(ps->get<bool>("use_gui")){
      Q_EMIT newVisualImage(cvMat2QImage(visual_img, 0)); //visual_idx=0
      Q_EMIT newDepthImage (cvMat2QImage(depth_mono8_img_,1));//overwrites last cvMat2QImage
    }
    return;
  }

  pointcloud_type::Ptr pc_col(new pointcloud_type());//will belong to node
  pcl::fromROSMsg(*point_cloud,*pc_col);
  cameraCallback(visual_img, pc_col, depth_mono8_img_);
}

// No cloud callback
void OpenNIListener::noCloudCallback(const sensor_msgs::msg::Image::ConstSharedPtr& visual_img_msg,
                                     const sensor_msgs::msg::Image::ConstSharedPtr& depth_img_msg,
                                     const sensor_msgs::msg::CameraInfo::ConstSharedPtr& cam_info_msg)
{
  ScopedTimer s(__FUNCTION__);
  RCLCPP_WARN_ONCE(rclcpp::get_logger("rgbdslam"), "First RGBD-Data Received");
  RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Received data from kinect");
  ParameterServer* ps = ParameterServer::instance();

  if(++data_id_ < ps->get<int>("skip_first_n_frames")
     || data_id_ % ps->get<int>("data_skip_step") != 0)
  {
    static rclcpp::Clock throttle_clock(RCL_ROS_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("rgbdslam"), throttle_clock, 1000, "Skipping Frame %i because of data_skip_step setting", data_id_);
    if(ps->get<bool>("use_gui")){//Show the image, even if not using it
      cv::Mat visual_img =  cv_bridge::toCvCopy(visual_img_msg)->image;
    }
    return;
  }

  //Convert images to OpenCV format
  cv::Mat depth_float_img = cv_bridge::toCvCopy(depth_img_msg)->image;
  cv::Mat visual_img;
  if(image_encoding_ == "bayer_grbg8"){
    cv_bridge::toCvShare(visual_img_msg);
    RCLCPP_INFO(rclcpp::get_logger("rgbdslam"), "Converting from Bayer to RGB");
    cv::cvtColor(cv_bridge::toCvCopy(visual_img_msg)->image, visual_img, cv::COLOR_BayerGR2RGB, 3);
  } else{
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rgbdslam"), "Encoding: " << visual_img_msg->encoding);
    visual_img =  cv_bridge::toCvCopy(visual_img_msg)->image;
  }

  if(visual_img.rows != depth_float_img.rows ||
     visual_img.cols != depth_float_img.cols){
    RCLCPP_WARN(rclcpp::get_logger("rgbdslam"), "depth and visual image differ in size! Rescaling Depth Data");
    cv::resize(depth_float_img, depth_float_img, visual_img.size(), 0,0,cv::INTER_NEAREST);
  }
  image_encoding_ = visual_img_msg->encoding;

  depthToCV8UC1(depth_float_img, depth_mono8_img_); //float can't be visualized or used as mask in float format

  if(asyncFrameDrop(depth_img_msg->header.stamp, visual_img_msg->header.stamp))
    return;

  if(pause_ && !getOneFrame_){
    if(ps->get<bool>("use_gui")){
      Q_EMIT newVisualImage(cvMat2QImage(visual_img, 0)); //visual_idx=0
      Q_EMIT newDepthImage (cvMat2QImage(depth_mono8_img_,1));//overwrites last cvMat2QImage
    }
    return;
  }
  noCloudCameraCallback(visual_img, depth_float_img, depth_mono8_img_, visual_img_msg->header, cam_info_msg);
}

void OpenNIListener::cameraCallback(cv::Mat visual_img,
                                    pointcloud_type::Ptr point_cloud,
                                    cv::Mat depth_mono8_img)
{
  ScopedTimer s(__FUNCTION__);
  if(point_cloud == NULL) {
    RCLCPP_WARN(rclcpp::get_logger("rgbdslam"), "Nullpointer for pointcloud");
  }
  if(getOneFrame_) { getOneFrame_ = false; }//if getOneFrame_ is set, unset it and skip check for  pause
  else if(pause_) { return; }//Visualization and nothing else

  //######### Main Work: create new node ##############################################################
  Node* node_ptr = new Node(visual_img, detector_, extractor_, point_cloud, depth_mono8_img);

  retrieveTransformations(pcl_conversions::fromPCL(point_cloud->header), node_ptr);
  callProcessing(visual_img, node_ptr);
}

void OpenNIListener::noCloudCameraCallback(cv::Mat visual_img,
                                           cv::Mat depth,
                                           cv::Mat depth_mono8_img,
                                           std_msgs::msg::Header depth_header,
                                           const sensor_msgs::msg::CameraInfo::ConstSharedPtr& cam_info)
{
  if(getOneFrame_) { //if getOneFrame_ is set, unset it and skip check for  pause
      getOneFrame_ = false;
  } else if(pause_) { //Visualization and nothing else
    return;
  }
  ScopedTimer s(__FUNCTION__);
  //######### Main Work: create new node ##############################################################
  Node* node_ptr = new Node(visual_img, depth, depth_mono8_img, cam_info, depth_header, detector_, extractor_);

  retrieveTransformations(depth_header, node_ptr);//Retrieve the transform between the lens and the base-link at capturing time;
  callProcessing(visual_img, node_ptr);
}

//Call function either regularly or as background thread
void OpenNIListener::callProcessing(cv::Mat visual_img, Node* node_ptr)
{
  if(!future_.isFinished()){
    ScopedTimer s("New Node is ready, waiting for graph manager.");
    future_.waitForFinished(); //Wait if GraphManager ist still computing.
  }

  //update for visualization of the feature flow
  visualization_img_ = visual_img; //No copy
  visualization_depth_mono8_img_ = depth_mono8_img_;//No copy
  //With this define, processNode runs in the background and after finishing visualizes the results
  //Thus another Callback can be started in the meantime, to create a new node in parallel
  if(ParameterServer::instance()->get<bool>("concurrent_node_construction")) {
    RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Processing Node in parallel to the construction of the next node");
    if(ParameterServer::instance()->get<bool>("use_gui")){
      //visual_img points to the data received in the callback - which might be deallocated after the callback returns.
      //This will happen before visualization if processNode is running in background, therefore the data needs to be cloned
      visualization_img_ = visual_img.clone();
      visualization_depth_mono8_img_ = depth_mono8_img_.clone();
      visualize_images(visualization_img_, depth_mono8_img_);
    }
    future_ = QtConcurrent::run(this, &OpenNIListener::processNode, node_ptr);
  }
  else { //Non-concurrent
    processNode(node_ptr);//regular function call
  }
}

void OpenNIListener::processNode(Node* new_node)
{
  ScopedTimer s(__FUNCTION__);
  ParameterServer* ps = ParameterServer::instance();
  Q_EMIT setGUIStatus("Adding Node to Graph");
  bool has_been_added = graph_mgr_->addNode(new_node);
  ++num_processed_;
  Q_EMIT setGUIInfo2(QString("Frames processed: ")+QString::number(num_processed_));

  ///ODOMETRY - Note: In ROS 2, tf2 doesn't have getLatestCommonTime, simplified this section
  if(has_been_added && !ps->get<std::string>("odom_frame_name").empty()){
    RCLCPP_INFO(rclcpp::get_logger("rgbdslam"), "Verifying Odometry Information");
    // Simplified: just try to add odometry with current time
    // In ROS 2, we would need to implement getLatestCommonTime equivalent
    graph_mgr_->addOdometry(node_->now(), tf_buffer_);
  }

  //######### Visualization code  #############################################
  if(ParameterServer::instance()->get<bool>("use_gui")){
    if(has_been_added){
      cv::Mat kp_img = visualization_img_.clone();
      graph_mgr_->drawFeatureFlow(visualization_img_, cv::Scalar(0,0,255), cv::Scalar(0,128,0) );
      Q_EMIT newFeatureFlowImage(cvMat2QImage(visualization_img_, 5)); //show registration
      cv::drawKeypoints(visualization_img_, new_node->feature_locations_2d_, kp_img, cv::Scalar(0,255,0), cv::DrawMatchesFlags::DEFAULT);
      Q_EMIT newFeatureImage(cvMat2QImage(kp_img, 4)); //show registration
    } else {
      cv::drawKeypoints(visualization_img_, new_node->feature_locations_2d_, visualization_img_, cv::Scalar(0, 100,0), cv::DrawMatchesFlags::DEFAULT);
      Q_EMIT newFeatureFlowImage(cvMat2QImage(visualization_img_, 2)); //show registration
    }
  }
  if(!has_been_added) {
    delete new_node;
    new_node = NULL;
  }
}

void OpenNIListener::togglePause(){
  pause_ = !pause_;
  RCLCPP_INFO(rclcpp::get_logger("rgbdslam"), "Pause toggled to: %s", pause_? "true":"false");
  if(pause_) Q_EMIT setGUIStatus("Processing Thread Paused");
  else Q_EMIT setGUIStatus("Processing Thread Running");
}

void OpenNIListener::getOneFrame(){
  getOneFrame_=true;
}

/// Create a QImage from image. The QImage stores its data in the rgba_buffers_ indexed by idx (reused/overwritten each call)
QImage OpenNIListener::cvMat2QImage(const cv::Mat& channel1, const cv::Mat& channel2, const cv::Mat& channel3, unsigned int idx)
{
  if(rgba_buffers_.size() <= idx){
      rgba_buffers_.resize(idx+1);
  }
  if(channel2.rows != channel1.rows || channel2.cols != channel1.cols ||
     channel3.rows != channel1.rows || channel3.cols != channel1.cols){
     RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "Image channels to be combined differ in size");
  }
  if(channel1.rows != rgba_buffers_[idx].rows || channel1.cols != rgba_buffers_[idx].cols){
    RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Created new rgba_buffer with index %i", idx);
    rgba_buffers_[idx] = cv::Mat( channel1.rows, channel1.cols, CV_8UC4);
  }
  cv::Mat mono_channel1 = channel1;
  if(channel1.type() != CV_8UC1) {
    mono_channel1 = cv::Mat( channel1.rows, channel1.cols, CV_8UC1);
    cv::cvtColor(channel1, mono_channel1, cv::COLOR_RGB2GRAY);
  }
  std::vector<cv::Mat> input;
  cv::Mat alpha( channel1.rows, channel1.cols, CV_8UC1, cv::Scalar(255));
  input.push_back(mono_channel1);
  input.push_back(channel2);
  input.push_back(channel3);
  input.push_back(alpha);
  cv::merge(input, rgba_buffers_[idx]);
  return QImage((unsigned char *)(rgba_buffers_[idx].data),
                rgba_buffers_[idx].cols, rgba_buffers_[idx].rows,
                rgba_buffers_[idx].step, QImage::Format_RGB32 );
}

/// Create a QImage from image. The QImage stores its data in the rgba_buffers_ indexed by idx (reused/overwritten each call)
QImage OpenNIListener::cvMat2QImage(const cv::Mat& image, unsigned int idx)
{
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("rgbdslam"), "Converting Matrix of type " << openCVCode2String(image.type()) << " to RGBA");
  if(rgba_buffers_.size() <= idx){
      rgba_buffers_.resize(idx+1);
  }
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("rgbdslam"), "Target Matrix is of type " << openCVCode2String(rgba_buffers_[idx].type()));
  if(image.rows != rgba_buffers_[idx].rows || image.cols != rgba_buffers_[idx].cols){
    RCLCPP_DEBUG(rclcpp::get_logger("rgbdslam"), "Created new rgba_buffer with index %i", idx);
    rgba_buffers_[idx] = cv::Mat( image.rows, image.cols, CV_8UC4);
  }
  char red_idx = 0, green_idx = 1, blue_idx = 2;
  if(image_encoding_.compare("rgb8") == 0) { red_idx = 2; blue_idx = 0; }
  cv::Mat alpha( image.rows, image.cols, CV_8UC1, cv::Scalar(255));
  cv::Mat in[] = { image, alpha };

  if(image.type() == CV_8UC1){
    int from_to[] = { 0,0,  0,1,  0,2,  1,3 };
    cv::mixChannels( in , 2, &rgba_buffers_[idx], 1, from_to, 4 );
  } else {
    int from_to[] = { red_idx,0,  green_idx,1,  blue_idx,2,  3,3 }; //BGR+A -> RGBA
    cv::mixChannels( in , 2, &rgba_buffers_[idx], 1, from_to, 4 );
  }
  return QImage((unsigned char *)(rgba_buffers_[idx].data),
                rgba_buffers_[idx].cols, rgba_buffers_[idx].rows,
                rgba_buffers_[idx].step, QImage::Format_RGB32 );
}

//Retrieve the transform between the lens and the base-link at capturing time
void OpenNIListener::retrieveTransformations(std_msgs::msg::Header depth_header, Node* node_ptr)
{
  ScopedTimer s(__FUNCTION__);
  ParameterServer* ps = ParameterServer::instance();
  std::string base_frame  = ps->get<std::string>("base_frame_name");
  std::string odom_frame  = ps->get<std::string>("odom_frame_name");
  std::string gt_frame    = ps->get<std::string>("ground_truth_frame_name");
  std::string depth_frame_id = depth_header.frame_id;
  rclcpp::Time depth_time = depth_header.stamp;
  geometry_msgs::msg::TransformStamped base2points;

  try{
    base2points = tf_buffer_->lookupTransform(base_frame, depth_frame_id, depth_time, tf2::durationFromSec(0.005));
  }
  catch (tf2::TransformException &ex){
    RCLCPP_WARN(rclcpp::get_logger("rgbdslam"), "%s", ex.what());
    RCLCPP_WARN(rclcpp::get_logger("rgbdslam"), "Using Standard kinect /openni_camera -> /openni_rgb_optical_frame as transformation");
    //emulate the transformation from kinect openni_camera frame to openni_rgb_optical_frame
    tf2::Quaternion q;
    q.setRPY(-1.57, 0, -1.57);
    base2points = createTransformStamped(tf2::Transform(q, tf2::Vector3(0, -0.04, 0)),
                                         depth_time, base_frame, depth_frame_id);
  }
  node_ptr->setBase2PointsTransform(base2points);

  if(!gt_frame.empty()){
    //Retrieve the ground truth data. For the first frame it will be
    //set as origin. the rest will be used to compare
    geometry_msgs::msg::TransformStamped ground_truth_transform;
    try{
      ground_truth_transform = tf_buffer_->lookupTransform(gt_frame, "/openni_camera", depth_time, tf2::durationFromSec(0.005));

      //HACK to comply with Jürgen Sturm's Ground truth
      tf2::Transform gt_tf;
      tf2::fromMsg(ground_truth_transform.transform, gt_tf);

      tf2::Quaternion q;
      q.setRPY(-1.57, 0, -1.57);
      tf2::Transform b2p(q, tf2::Vector3(0, -0.04, 0));
      gt_tf = gt_tf * b2p;

      ground_truth_transform.transform = tf2::toMsg(gt_tf);
    }
    catch (tf2::TransformException &ex){
      static rclcpp::Clock throttle_clock(RCL_ROS_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("rgbdslam"), throttle_clock, 5000, "%s - Using Identity for Ground Truth", ex.what());
      ground_truth_transform = createTransformStamped(tf2::Transform::getIdentity(),
                                                      depth_time, "missing_ground_truth", "/openni_camera");
    }
    printTransform("Ground Truth", ground_truth_transform);
    node_ptr->setGroundTruthTransform(ground_truth_transform);
  }

  if(!odom_frame.empty()){
    //Retrieve the odometry data
    geometry_msgs::msg::TransformStamped current_odom_transform;
    try{
      current_odom_transform = tf_buffer_->lookupTransform(depth_frame_id, odom_frame, depth_time, tf2::durationFromSec(0.005));
    }
    catch (tf2::TransformException &ex){
      static rclcpp::Clock throttle_clock(RCL_ROS_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("rgbdslam"), throttle_clock, 5000, "%s - No odometry available", ex.what());
      current_odom_transform = createTransformStamped(tf2::Transform::getIdentity(),
                                                      depth_time, "missing_odometry", depth_frame_id);
    }
    printTransform("Odometry", current_odom_transform);
    node_ptr->setOdomTransform(current_odom_transform);
  }
  // End: Fill in Transformation -----------------------------------------------------------------------
}

void OpenNIListener::loadPCDFiles(QStringList file_list) {
  RCLCPP_ERROR(rclcpp::get_logger("rgbdslam"), "loadPCDFiles() not implemented for ROS 2");
}
