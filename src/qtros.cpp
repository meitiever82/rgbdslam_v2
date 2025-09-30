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


#include "qtros.h"

QtROS::QtROS(int argc, char *argv[], const char* node_name) {
  std::cout << "Initializing Node...\n";
  rclcpp::init(argc, argv);
  node_ = rclcpp::Node::make_shared(node_name); //Use node name as Ros Namespace
  RCLCPP_INFO(node_->get_logger(), "Connected to ROS 2");
  quitfromgui = false;
}

void QtROS::quitNow(){
  quitfromgui = true;
}

void QtROS::run(){
  rclcpp::Rate r(30); // 30 hz. Kinect has 30hz and we are far from processing every frame anyhow.
  while(rclcpp::ok() && !quitfromgui) {
    rclcpp::spin_some(node_);
    r.sleep();
  }
  if (!quitfromgui) {
    Q_EMIT rosQuits();
    RCLCPP_INFO(node_->get_logger(), "ROS-Node Terminated");
    rclcpp::shutdown();//Not sure if necessary
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));
  exit(0);//Try Quick Exit
}
