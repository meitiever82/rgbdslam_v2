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
#include <QtGui>
#include <QPixmap>
#include <QFont>
#include <QIcon>
#include <QKeySequence>
#include "ros_service_ui.h"
#include <limits>
#include <rclcpp/rclcpp.hpp>

RosUi::RosUi(const char* service_namespace, rclcpp::Node::SharedPtr node) : filename("quicksave.pcd"), record_on(false), node_(node)
{
    server = node_->create_service<rgbdslam::srv::RgbdslamRosUi>(
        std::string(service_namespace) + "/ros_ui",
        std::bind(&RosUi::services, this, std::placeholders::_1, std::placeholders::_2));

    server_b = node_->create_service<rgbdslam::srv::RgbdslamRosUiB>(
        std::string(service_namespace) + "/ros_ui_b",
        std::bind(&RosUi::services_b, this, std::placeholders::_1, std::placeholders::_2));

    server_f = node_->create_service<rgbdslam::srv::RgbdslamRosUiF>(
        std::string(service_namespace) + "/ros_ui_f",
        std::bind(&RosUi::services_f, this, std::placeholders::_1, std::placeholders::_2));

    server_s = node_->create_service<rgbdslam::srv::RgbdslamRosUiS>(
        std::string(service_namespace) + "/ros_ui_s",
        std::bind(&RosUi::services_s, this, std::placeholders::_1, std::placeholders::_2));

    this->pause_on = ParameterServer::instance()->get<bool>("start_paused");
}


void RosUi::sendFinished() {
    RCLCPP_INFO(node_->get_logger(), "Finished Sending");
}


void RosUi::pause(bool _pause_on) {
    if(this->pause_on == _pause_on){
        return;
    }
    this->pause_on = _pause_on;
    Q_EMIT togglePause();
    if(!_pause_on) {
        RCLCPP_INFO(node_->get_logger(), "Processing.");
    } else {
        RCLCPP_INFO(node_->get_logger(), "Stopped processing.");
    }
}


void RosUi::services(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUi::Request> req,
                     std::shared_ptr<rgbdslam::srv::RgbdslamRosUi::Response> res)
{
  RCLCPP_INFO(node_->get_logger(), "Got Service Request. Command: %s", req->command.c_str());
  if     (req->command == "reset"          ){ Q_EMIT reset(); }
  else if(req->command == "quick_save"     ){ Q_EMIT saveAllClouds(filename); }
  else if(req->command == "save_g2o_graph" ){ Q_EMIT saveG2OGraph("graph.g2o"); }
  else if(req->command == "save_trajectory"){ Q_EMIT saveTrajectory("trajectory"); }
  else if(req->command == "send_all"       ){ Q_EMIT sendAllClouds();}
  else if(req->command == "frame"          ){ Q_EMIT getOneFrame(); }
  else if(req->command == "delete_frame"   ){ Q_EMIT deleteLastFrame(); }
  else if(req->command == "optimize"       ){ Q_EMIT optimizeGraph(); }
  else if(req->command == "reload_config"  ){ ParameterServer::instance()->getValues();}
    else{
      RCLCPP_ERROR(node_->get_logger(), "Invalid service call command: %s", req->command.c_str());
      RCLCPP_ERROR(node_->get_logger(), "RGBDSLAM's services have changed in Feb '13, please revise your service calls");
      RCLCPP_INFO(node_->get_logger(), "Valid commands are: {\n - reset\n - frame\n - quick_save\n -  send_all\n -  delete_frame\n -  optimize\n -  reload_config\n - save_trajectory\n}");
      res->success = false;
      return;
    }
  res->success = true;
}

void RosUi::services_b(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiB::Request> req,
                       std::shared_ptr<rgbdslam::srv::RgbdslamRosUiB::Response> res)
{
  RCLCPP_INFO(node_->get_logger(), "Got Service Request. Command: %s. Value: %s", req->command.c_str(), (req->value ? "True" : "False"));
  if     (req->command == "pause"            ){ pause(req->value); }
  else if(req->command == "mapping"          ){ Q_EMIT toggleMapping(req->value); }
  else if(req->command == "store_pointclouds"){ toggleCloudStorage(req->value); }
    else{
      RCLCPP_ERROR(node_->get_logger(), "Invalid service call commands: %s", req->command.c_str());
      RCLCPP_ERROR(node_->get_logger(), "Valid commands are: {pause, record, mapping, store_pointclouds}");
      res->success = false;
      return;
    }
  res->success = true;
}

void RosUi::services_s(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiS::Request> req,
                       std::shared_ptr<rgbdslam::srv::RgbdslamRosUiS::Response> res)
{
    RCLCPP_INFO(node_->get_logger(), "Got Service Request. Command: %s. Value: %s", req->command.c_str(), req->value.c_str());
    QString filename = QString::fromStdString(req->value);
    if     (req->command == "save_octomap"   ){ Q_EMIT saveOctomapSig(filename); }
    else if(req->command == "save_cloud"     ){ Q_EMIT saveAllClouds(filename); }
    else if(req->command == "save_g2o_graph" ){ Q_EMIT saveG2OGraph(filename); }
    else if(req->command == "save_trajectory"){ Q_EMIT saveTrajectory(filename); }
    else if(req->command == "save_features"  ){ Q_EMIT saveAllFeatures(filename); }
    else if(req->command == "save_individual"){ Q_EMIT saveIndividualClouds(filename); }
    else{
        RCLCPP_ERROR(node_->get_logger(), "Invalid service call command: %s", req->command.c_str());
        RCLCPP_INFO(node_->get_logger(), "Valid commands are: {\n - save_octomap\n -  save_cloud\n -  save_g2o_graph\n -  save_trajectory\n -  save_features\n -  save_individual\n}");
        res->success = false;
        return;
    }
    res->success = true;
}

void RosUi::services_f(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiF::Request> req,
                       std::shared_ptr<rgbdslam::srv::RgbdslamRosUiF::Response> res)
{
    RCLCPP_INFO(node_->get_logger(), "Got Service Request. Command: %s. Value: %f", req->command.c_str(), req->value);
    if(req->command == "set_max"){
        Q_EMIT setMaxDepth(req->value/100.0);
        res->success = true;
    }
    else{
        RCLCPP_ERROR(node_->get_logger(), "Command is set_max");
        res->success = false;
    }
}

void RosUi::toggleCloudStorage(bool storage) {
  ParameterServer::instance()->set("store_pointclouds", storage);
  if(storage) RCLCPP_INFO(node_->get_logger(), "Point clouds will be stored");
  else RCLCPP_INFO(node_->get_logger(), "Point clouds will not be stored");
}
