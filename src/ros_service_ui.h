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
#ifndef ROS_UI_H
#define ROS_UI_H

#include <QMainWindow>
#include <QGridLayout>
//#include "glviewer.h"
#include "parameter_server.h"
#include <QObject>
#include "rgbdslam/srv/rgbdslam_ros_ui.hpp"
#include "rgbdslam/srv/rgbdslam_ros_ui_b.hpp"
#include "rgbdslam/srv/rgbdslam_ros_ui_f.hpp"
#include "rgbdslam/srv/rgbdslam_ros_ui_s.hpp"

class QAction;

//!Headless version of the Graphical_UI
/**works with service-calls and offers the possibility to run rgbdslam without a GUI */
class RosUi: public QObject{
    Q_OBJECT

    ///a service-client for all methods not needing an argument: {reset, quick_save, save_all, save_individual, send_all, delete_frame}
    void services(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUi::Request> req,
                  std::shared_ptr<rgbdslam::srv::RgbdslamRosUi::Response> res);
    ///a service-client for all methods with bool as argument: {pause, record}
    void services_b(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiB::Request> req,
                    std::shared_ptr<rgbdslam::srv::RgbdslamRosUiB::Response> res);
    ///a service-client for floats, e.g., for changing the maximal depth of a point: {set_max}
    void services_f(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiF::Request> req,
                    std::shared_ptr<rgbdslam::srv::RgbdslamRosUiF::Response> res);
    ///a service-client for commands with string arguments, e.g. a filename
    void services_s(const std::shared_ptr<rgbdslam::srv::RgbdslamRosUiS::Request> req,
                    std::shared_ptr<rgbdslam::srv::RgbdslamRosUiS::Response> res);
Q_SIGNALS:
    ///User selected to reset the graph
    void reset(); 
    ///User selected to start or resume processing
    void togglePause();
    ///User selected to do SLAM or Localization only
    void toggleMapping(bool);
    ///User wants the next frame to be processed
    void getOneFrame();
    ///User wants the last node to be removed from the graph
    void deleteLastFrame();
    void sendAllClouds(); ///< Signifies the sending of the whole model
    ///User wants the current world model to be saved to a pcd-file or ply file
    void saveAllClouds(QString filename);
    ///User wants the current world model to be saved to an octomap 
    void saveOctomapSig(QString filename);
    ///User wants the feature locations and descriptions saved to yaml or xml file
    void saveAllFeatures(QString filename);
    ///User wants the g2o graph saved 
    void saveG2OGraph(QString filename);
    ///User wants the current world model to be saved to one pcd-file per node
    void saveIndividualClouds(QString file_basename);
    void setMaxDepth(float max_depth);
    ///User wants logfiles of the trajectory estimate (and ground truth if available)
    void saveTrajectory(QString);
    ///Trigger graph optimizer
    void optimizeGraph();
     
public Q_SLOTS:
    void sendFinished();

public:
    RosUi(const char* service_namespace, rclcpp::Node::SharedPtr node);

private:
    void pause(bool);
    void toggleCloudStorage(bool);
private:
    bool pause_on;
    QString filename;
    bool record_on;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Service<rgbdslam::srv::RgbdslamRosUi>::SharedPtr server;
    rclcpp::Service<rgbdslam::srv::RgbdslamRosUiB>::SharedPtr server_b;
    rclcpp::Service<rgbdslam::srv::RgbdslamRosUiF>::SharedPtr server_f;
    rclcpp::Service<rgbdslam::srv::RgbdslamRosUiS>::SharedPtr server_s;
};

#endif
