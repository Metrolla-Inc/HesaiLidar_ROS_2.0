/************************************************************************************************
  Copyright(C)2023 Hesai Technology Co., Ltd.
  All code in this repository is released under the terms of the following [Modified BSD License.]
  Modified BSD License:
  Redistribution and use in source and binary forms,with or without modification,are permitted 
  provided that the following conditions are met:
  *Redistributions of source code must retain the above copyright notice,this list of conditions 
   and the following disclaimer.
  *Redistributions in binary form must reproduce the above copyright notice,this list of conditions and 
   the following disclaimer in the documentation and/or other materials provided with the distribution.
  *Neither the names of the University of Texas at Austin,nor Austin Robot Technology,nor the names of 
   other contributors maybe used to endorse or promote products derived from this software without 
   specific prior written permission.
  THIS SOFTWARE IS PROVIDED BY THE COPYRIGH THOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED 
  WARRANTIES,INCLUDING,BUT NOT LIMITED TO,THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A 
  PARTICULAR PURPOSE ARE DISCLAIMED.IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR 
  ANY DIRECT,INDIRECT,INCIDENTAL,SPECIAL,EXEMPLARY,OR CONSEQUENTIAL DAMAGES(INCLUDING,BUT NOT LIMITED TO,
  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;LOSS OF USE,DATA,OR PROFITS;OR BUSINESS INTERRUPTION)HOWEVER 
  CAUSED AND ON ANY THEORY OF LIABILITY,WHETHER IN CONTRACT,STRICT LIABILITY,OR TORT(INCLUDING NEGLIGENCE 
  OR OTHERWISE)ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,EVEN IF ADVISED OF THE POSSIBILITY OF 
  SUCHDAMAGE.
************************************************************************************************/

/*
 * File: hesai_ros_driver_node.cc
 * Author: Zhang Yu <zhangyu@hesaitech.com>
 * Description: Hesai sdk node for CPU
 * Created on June 12, 2023, 10:46 AM
 */

#include "manager/node_manager.h"
#include "manager/recording_state.hpp"
#include <signal.h>
#include <cstdlib>
#include <iostream>
#include "Version.h"
#ifdef ROS_FOUND
#include <ros/ros.h>
#include <ros/package.h>
#elif ROS2_FOUND
#include <rclcpp/rclcpp.hpp>
#endif

#ifdef ROS2_FOUND
std::mutex g_mtx;
std::condition_variable g_cv;
#endif

bool sig_recv = false;
static void sigHandler(int sig)
{
  sig_recv = true;
#ifdef ROS_FOUND
  ros::shutdown();
#elif ROS2_FOUND
  g_cv.notify_all();
#endif
}

int main(int argc, char** argv)
{
  std::cout << "-------- Hesai Lidar ROS V" << VERSION_MAJOR << "." << VERSION_MINOR << "." << VERSION_TINY << " --------" << std::endl;
  signal(SIGINT, sigHandler);  ///< bind ctrl+c signal with the sigHandler function
  signal(SIGTERM, sigHandler);  ///< docker stop: as PID 1 in a container SIGTERM is otherwise ignored
#ifdef ROS_FOUND
  ros::init(argc, argv, "hesai_ros_driver_node", ros::init_options::NoSigintHandler);
#elif ROS2_FOUND
  rclcpp::init(argc, argv);
#endif

  std::string config_path;

#ifdef RUN_IN_ROS_WORKSPACE
   config_path = ros::package::getPath("hesai_ros_driver");
#else
   config_path = (std::string)PROJECT_PATH;
#endif

   config_path += "/config/config.yaml";

#ifdef ROS_FOUND
  ros::NodeHandle priv_hh("~");
  std::string path;
  priv_hh.param("config_path", path, std::string(""));
  if (!path.empty())
  {
    config_path = path;
  }
#elif ROS2_FOUND
  // workaround to get config_path from ros parameter
  auto node = rclcpp::Node::make_shared("hesai_ros_driver_node");
  std::string path = node->declare_parameter<std::string>("config_path", "");
  // Metrolla: recording playback (RECORDING_FILE, docker/hesai_env.py sets these).
  const bool metrolla_recording = node->declare_parameter<bool>("metrolla_recording", false);
  const std::string recording_state_file = node->declare_parameter<std::string>("recording_state_file", "");
  node.reset();
  if (!path.empty())
  {
    config_path = path;
  }
#endif

  YAML::Node config;
  config = YAML::LoadFile(config_path);
  std::shared_ptr<NodeManager> demo_ptr = std::make_shared<NodeManager>();
  demo_ptr->Init(config);
  demo_ptr->Start();
#ifdef ROS2_FOUND
  // Metrolla: with a recording the node never ends by itself. After a single play
  // (RECORDING_LOOP=0) it logs one line, writes the "ended" state and stays up publishing nothing,
  // so a restart policy cannot replay the file by accident. Loops are counted from the clouds
  // (manager/recording_state.hpp). Without metrolla_recording the vendor loop below runs as before.
  if (metrolla_recording) {
    auto& state = metrolla::RecordingState::Get();
    const char* started_at = std::getenv("METROLLA_RECORDING_STARTED_AT");
    state.Configure(recording_state_file, started_at ? started_at : "");
    bool ended = false;
    while (sig_recv == false) {
      if (!ended) {
        bool all_ended = !demo_ptr->GetSourcesDriver().empty();
        for (auto& source : demo_ptr->GetSourcesDriver()) {
          auto* lidar = source->driver_ptr_ ? source->driver_ptr_->lidar_ptr_ : nullptr;
          all_ended = all_ended && lidar != nullptr && lidar->IsPlayEnded();
        }
        if (all_ended) {
          ended = true;
          state.End();
          std::cerr << "recording ended (played once)" << std::endl;
        }
      }
      state.Poll();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    demo_ptr->Stop();
    return 0;
  }
#endif
  // you can chose [!demo_ptr->IsPlayEnded()] or [1] 
  // If you chose !demo_ptr->IsPlayEnded(), ROS node will end with the end of the PCAP.
  // If you select 1, the ROS node does not end with the end of the PCAP.
  while (!demo_ptr->IsPlayEnded() && sig_recv == false)
  {
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  demo_ptr->Stop();
  return 0;
}
