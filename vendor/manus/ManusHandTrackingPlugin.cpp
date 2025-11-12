// SPDX-FileCopyrightText: Copyright (c) 2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "ManusHandTrackingPlugin.h"

#include "ManusSDK.h"
#include "ManusSDKTypeInitializers.h"
#include "isaac-handtracking-plugin/IsaacSimHandTrackerCAPI.h"
#include "isaac-handtracking-plugin/IsaacSimHandTrackerRegistration.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace xr
{
namespace input_devices
{
class IsaacSimManusTracker;
}
} // namespace xr
} // namespace isaacsim
namespace
{
using isaacsim::xr::input_devices::IsaacSimManusTracker;
static std::unique_ptr<IsaacSimManusTracker> g_tracker_instance;
static std::mutex g_tracker_mutex;

// Helper function to write logs to both console and file
static void LogToFile(const std::string& message)
{
    const char* log_file = "/tmp/isaac_hand_tracker.log";
    
    // Console output
    std::cout << message << std::endl;
    
    // File output
    try
    {
        std::ofstream file(log_file, std::ios::app);
        if (file.is_open())
        {
            auto now = std::chrono::system_clock::now();
            auto time = std::chrono::system_clock::to_time_t(now);
            file << "[" << std::ctime(&time);
            file.seekp(-1, std::ios_base::end);  // Remove newline from ctime
            file << "] " << message << "\n";
            file.close();
        }
    }
    catch (...)
    {
        // Silently fail if file logging doesn't work
    }
}
} // namespace

struct ManusHandTrackingPlugin
{
    static bool Initialize()
    {
        // Create singleton tracker instance and initialize
        {
            std::lock_guard<std::mutex> lock(g_tracker_mutex);
            if (!g_tracker_instance)
            {
                g_tracker_instance = std::make_unique<IsaacSimManusTracker>();
                if (!g_tracker_instance->initialize())
                {
                    g_tracker_instance.reset();
                    return false;
                }
            }
        }
        return true;
    }

    static bool GetData(IsaacSimHandJointPose* out_joint_poses, int out_joint_pose_count)
    {
        const int required_count = ISAACSIM_HAND_COUNT * ISAACSIM_HAND_JOINT_COUNT;
        if (!out_joint_poses || out_joint_pose_count < required_count)
        {
            return false;
        }
        IsaacSimManusTracker* tracker = nullptr;
        {
            std::lock_guard<std::mutex> lock(g_tracker_mutex);
            tracker = g_tracker_instance.get();
        }
        if (!tracker)
        {
            return false;
        }

        const auto glove_data = tracker->get_glove_data();

        const std::string hand_prefixes[ISAACSIM_HAND_COUNT] = { "left", "right" };
        bool any_available = false;

        for (int hand_index = 0; hand_index < ISAACSIM_HAND_COUNT; ++hand_index)
        {
            const std::string pos_key = hand_prefixes[hand_index] + std::string("_position");
            const std::string orient_key = hand_prefixes[hand_index] + std::string("_orientation");

            const std::vector<float>* pos = nullptr;
            const std::vector<float>* orient = nullptr;

            if (auto itp = glove_data.find(pos_key); itp != glove_data.end())
                pos = &itp->second;
            if (auto ito = glove_data.find(orient_key); ito != glove_data.end())
                orient = &ito->second;

            const int available_joints_from_pos = pos ? static_cast<int>(pos->size() / 3) : 0;
            const int available_joints_from_orient = orient ? static_cast<int>(orient->size() / 4) : 0;
            const int available =
                std::min({ ISAACSIM_HAND_JOINT_COUNT, available_joints_from_pos, available_joints_from_orient });
            any_available = any_available || (available > 0);

            for (int joint_index = 0; joint_index < ISAACSIM_HAND_JOINT_COUNT; ++joint_index)
            {
                const int out_index = hand_index * ISAACSIM_HAND_JOINT_COUNT + joint_index;
                if (joint_index < available)
                {
                    // For wrist joint (index 0), use tracker position if available
                    if (joint_index == 0)
                    {
                        std::lock_guard<std::mutex> tracker_lock(tracker->tracker_wrist_mutex);
                        const auto& tracker_pos = (hand_index == 0) ? tracker->left_tracker_wrist_pos 
                                                                    : tracker->right_tracker_wrist_pos;
                        if (!tracker_pos.empty())
                        {
                            // Use tracker wrist position
                            out_joint_poses[out_index].position[0] = tracker_pos[0];
                            out_joint_poses[out_index].position[1] = tracker_pos[1];
                            out_joint_poses[out_index].position[2] = tracker_pos[2];
                        }
                        else
                        {
                            // Fallback to glove position
                            out_joint_poses[out_index].position[0] = (*pos)[joint_index * 3 + 0];
                            out_joint_poses[out_index].position[1] = (*pos)[joint_index * 3 + 1];
                            out_joint_poses[out_index].position[2] = (*pos)[joint_index * 3 + 2];
                        }
                    }
                    else
                    {
                        // For finger joints, use glove position
                        out_joint_poses[out_index].position[0] = (*pos)[joint_index * 3 + 0];
                        out_joint_poses[out_index].position[1] = (*pos)[joint_index * 3 + 1];
                        out_joint_poses[out_index].position[2] = (*pos)[joint_index * 3 + 2];
                    }
                    out_joint_poses[out_index].orientation[0] = (*orient)[joint_index * 4 + 1];
                    out_joint_poses[out_index].orientation[1] = (*orient)[joint_index * 4 + 2];
                    out_joint_poses[out_index].orientation[2] = (*orient)[joint_index * 4 + 3];
                    out_joint_poses[out_index].orientation[3] = (*orient)[joint_index * 4 + 0];
                    out_joint_poses[out_index].radius = 0.01f;
                    out_joint_poses[out_index].locationFlags = ISAACSIM_HAND_JOINT_LOCATION_FLAGS_POSITION_VALID |
                                                               ISAACSIM_HAND_JOINT_LOCATION_FLAGS_ORIENTATION_VALID;
                }
                else
                {
                    out_joint_poses[out_index].position[0] = 0.0f;
                    out_joint_poses[out_index].position[1] = 0.0f;
                    out_joint_poses[out_index].position[2] = 0.0f;
                    out_joint_poses[out_index].orientation[0] = 0.0f;
                    out_joint_poses[out_index].orientation[1] = 0.0f;
                    out_joint_poses[out_index].orientation[2] = 0.0f;
                    out_joint_poses[out_index].orientation[3] = 1.0f;
                    out_joint_poses[out_index].radius = 0.01f;
                    out_joint_poses[out_index].locationFlags = 0;
                }
            }
        }
        return any_available;
    }

    static void Shutdown()
    {
        std::unique_ptr<IsaacSimManusTracker> to_cleanup;
        {
            std::lock_guard<std::mutex> lock(g_tracker_mutex);
            to_cleanup.swap(g_tracker_instance);
        }
        if (to_cleanup)
        {
            to_cleanup->cleanup();
        }
    }

    static bool SendData(const float* left_hand_positions,
                         int left_positions_count,
                         const float* left_hand_rotations,
                         int left_rotations_count,
                         const float* right_hand_positions,
                         int right_positions_count,
                         const float* right_hand_rotations,
                         int right_rotations_count)
    {
        if (!left_hand_positions || !left_hand_rotations || !right_hand_positions || !right_hand_rotations)
        {
            std::cerr << "SendData: invalid input - null pointers provided" << std::endl;
            return false;
        }

        if (left_positions_count <= 0 || left_rotations_count <= 0 || right_positions_count <= 0 ||
            right_rotations_count <= 0)
        {
            std::cerr << "SendData: invalid input - non-positive counts provided" << std::endl;
            return false;
        }

        IsaacSimManusTracker* tracker = nullptr;
        {
            std::lock_guard<std::mutex> lock(g_tracker_mutex);
            tracker = g_tracker_instance.get();
        }

        if (!tracker)
        {
            std::cerr << "SendData: [ERROR] tracker not initialized - did you call IsaacSimHandTracker_Initialize()?" << std::endl;
            return false;
        }

        try
        {
            // Convert C arrays to std::vector
            std::vector<float> left_pos(left_hand_positions, left_hand_positions + left_positions_count);
            std::vector<float> left_rot(left_hand_rotations, left_hand_rotations + left_rotations_count);
            std::vector<float> right_pos(right_hand_positions, right_hand_positions + right_positions_count);
            std::vector<float> right_rot(right_hand_rotations, right_hand_rotations + right_rotations_count);

            // Call the C++ implementation and return its result
            return tracker->send_hand_tracker_data(left_pos, left_rot, right_pos, right_rot);
        }
        catch (const std::exception& e)
        {
            std::cerr << "SendData: exception - " << e.what() << std::endl;
            return false;
        }
    }
};

namespace isaacsim
{
namespace xr
{
namespace input_devices
{

IsaacSimManusTracker* IsaacSimManusTracker::s_instance = nullptr;
std::mutex IsaacSimManusTracker::s_instance_mutex;

IsaacSimManusTracker::IsaacSimManusTracker() = default;

IsaacSimManusTracker::~IsaacSimManusTracker()
{
    cleanup();
}

bool IsaacSimManusTracker::initialize()
{
    {
        std::lock_guard<std::mutex> lock(s_instance_mutex);
        if (s_instance != nullptr)
        {
            std::cerr << "ManusTracker instance already exists - only one instance allowed" << std::endl;
            return false;
        }
        s_instance = this;
    }

    std::cout << "Initializing Manus SDK..." << std::endl;
    const SDKReturnCode t_InitializeResult = CoreSdk_InitializeIntegrated();
    //const SDKReturnCode t_InitializeResult = CoreSdk_InitializeCore();
    if (t_InitializeResult != SDKReturnCode::SDKReturnCode_Success)
    {
        std::cerr << "Failed to initialize Manus SDK, error code: " << static_cast<int>(t_InitializeResult) << std::endl;
        std::lock_guard<std::mutex> lock(s_instance_mutex);
        s_instance = nullptr;
        return false;
    }
    std::cout << "Manus SDK initialized successfully" << std::endl;

    RegisterCallbacks();

    CoordinateSystemVUH t_VUH;
    CoordinateSystemVUH_Init(&t_VUH);
    t_VUH.handedness = Side::Side_Right;
    t_VUH.up = AxisPolarity::AxisPolarity_PositiveZ;
    t_VUH.view = AxisView::AxisView_XFromViewer;
    t_VUH.unitScale = 1.0f;

    std::cout << "Setting up coordinate system (Z-up, right-handed, meters)..." << std::endl;
    const SDKReturnCode t_CoordinateResult = CoreSdk_InitializeCoordinateSystemWithVUH(t_VUH, true);

    if (t_CoordinateResult != SDKReturnCode::SDKReturnCode_Success)
    {
        std::cerr
            << "Failed to initialize Manus SDK coordinate system, error code: " << static_cast<int>(t_CoordinateResult)
            << std::endl;
        std::lock_guard<std::mutex> lock(s_instance_mutex);
        s_instance = nullptr;
        return false;
    }
    std::cout << "Coordinate system initialized successfully" << std::endl;

    ConnectToGloves();
    return true;
}

std::unordered_map<std::string, std::vector<float>> IsaacSimManusTracker::get_glove_data()
{
    std::lock_guard<std::mutex> lock(output_map_mutex);
    return output_map;
}

void IsaacSimManusTracker::cleanup()
{
    std::lock_guard<std::mutex> lock(s_instance_mutex);
    if (s_instance == this)
    {
        CoreSdk_RegisterCallbackForRawSkeletonStream(nullptr);
        CoreSdk_RegisterCallbackForLandscapeStream(nullptr);
        CoreSdk_RegisterCallbackForErgonomicsStream(nullptr);
        DisconnectFromGloves();
        CoreSdk_ShutDown();
        s_instance = nullptr;
    }
}

void IsaacSimManusTracker::RegisterCallbacks()
{
    CoreSdk_RegisterCallbackForRawSkeletonStream(OnSkeletonStream);
    CoreSdk_RegisterCallbackForLandscapeStream(OnLandscapeStream);
    CoreSdk_RegisterCallbackForErgonomicsStream(OnErgonomicsStream);
}

void IsaacSimManusTracker::ConnectToGloves()
{
    bool connected = false;
    const int max_attempts = 30; // Maximum connection attempts
    const auto retry_delay = std::chrono::milliseconds(1000); // 1 second delay between attempts
    int attempts = 0;

    std::cout << "Looking for Manus gloves..." << std::endl;

    while (!connected && attempts < max_attempts)
    {
        attempts++;

        if (const auto start_result = CoreSdk_LookForHosts(1, false); start_result != SDKReturnCode::SDKReturnCode_Success)
        {
            std::cerr << "Failed to look for hosts (attempt " << attempts << "/" << max_attempts << ")" << std::endl;
            std::this_thread::sleep_for(retry_delay);
            continue;
        }

        uint32_t number_of_hosts_found{};
        if (const auto number_result = CoreSdk_GetNumberOfAvailableHostsFound(&number_of_hosts_found);
            number_result != SDKReturnCode::SDKReturnCode_Success)
        {
            std::cerr << "Failed to get number of available hosts (attempt " << attempts << "/" << max_attempts << ")"
                      << std::endl;
            std::this_thread::sleep_for(retry_delay);
            continue;
        }

        if (number_of_hosts_found == 0)
        {
            std::cerr << "Failed to find hosts (attempt " << attempts << "/" << max_attempts << ")" << std::endl;
            std::this_thread::sleep_for(retry_delay);
            continue;
        }

        std::vector<ManusHost> available_hosts(number_of_hosts_found);

        if (const auto hosts_result = CoreSdk_GetAvailableHostsFound(available_hosts.data(), number_of_hosts_found);
            hosts_result != SDKReturnCode::SDKReturnCode_Success)
        {
            std::cerr << "Failed to get available hosts (attempt " << attempts << "/" << max_attempts << ")" << std::endl;
            std::this_thread::sleep_for(retry_delay);
            continue;
        }

        //Select host index based off IP
        uint32_t selected_host_index = 0;
        // for (uint32_t i = 0; i < number_of_hosts_found; ++i)
        // {
        //     std::string ip_address(available_hosts[i].ipAddress);
        //     //do partial string match to avoid issues with different ports
        //     if (ip_address.find("172.16.25.114") != std::string::npos) // NEVIN
        //     {
        //         selected_host_index = i;
        //         break;
        //     }
        // }

        if (const auto connect_result = CoreSdk_ConnectToHost(available_hosts[selected_host_index]);
            connect_result == SDKReturnCode::SDKReturnCode_NotConnected)
        {
            std::cerr << "Failed to connect to host (attempt " << attempts << "/" << max_attempts << ")" << std::endl;
            std::this_thread::sleep_for(retry_delay);
            continue;
        }

        //Set Raw Skeleton hand motion to use the incoming tracker data
        if (const auto handmotion_result = CoreSdk_SetRawSkeletonHandMotion(HandMotion::HandMotion_Tracker);
            handmotion_result != SDKReturnCode::SDKReturnCode_Success)
        {
            std::cerr << "Failed to set raw skeleton hand motion" << std::endl;
            continue;
        }

        connected = true;
        is_connected = true;
        std::cout << "Successfully connected to Manus host after " << attempts << " attempts" << std::endl;
    }

    if (!connected)
    {
        std::cerr << "Failed to connect to Manus gloves after " << max_attempts << " attempts" << std::endl;
        throw std::runtime_error("Failed to connect to Manus gloves");
    }
}

void IsaacSimManusTracker::DisconnectFromGloves()
{
    if (is_connected)
    {
        CoreSdk_Disconnect();
        is_connected = false;
        std::cout << "Disconnected from Manus gloves" << std::endl;
    }
}

void IsaacSimManusTracker::SetTrackerOffsets(uint32_t user_id)
{
    // Set up tracker offset with -90 degree rotation over Z-axis (up axis)
    // The rotation quaternion for -90 degrees around Z-axis is [0.7071, 0, 0, -0.7071]
    // Using (w, x, y, z) format where w=cos(theta/2), (x,y,z)=sin(theta/2)*axis
    TrackerOffset left_offset;
    left_offset.translation = { 0.0f, 0.0f, 0.0f };  // No translation offset
    left_offset.rotation = { 0.49999997f, -0.49999997f, 0.49999997f, 0.49999997f }; 
    //left_offset.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
    left_offset.entryType = TrackerOffsetType::TrackerOffsetType_LeftHandTrackerToCasing;

    SDKReturnCode left_result = CoreSdk_SetTrackerOffset(user_id, &left_offset);
    if (left_result != SDKReturnCode::SDKReturnCode_Success)
    {
        std::cerr << "SetTrackerOffsets: Failed to set left hand tracker offset (error: " 
                  << static_cast<int>(left_result) << ")" << std::endl;
    }
    else
    {
        std::cout << "SetTrackerOffsets: Successfully set left hand tracker offset" << std::endl;
    }

    // Set right hand tracker offset
    TrackerOffset right_offset;
    right_offset.translation = { 0.0f, 0.0f, 0.0f };  // No translation offset
    right_offset.rotation = { 0.49999997f, -0.49999997f, 0.49999997f, 0.49999997f }; 
    //right_offset.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
    right_offset.entryType = TrackerOffsetType::TrackerOffsetType_RightHandTrackerToCasing;

    SDKReturnCode right_result = CoreSdk_SetTrackerOffset(user_id, &right_offset);
    if (right_result != SDKReturnCode::SDKReturnCode_Success)
    {
        std::cerr << "SetTrackerOffsets: Failed to set right hand tracker offset (error: " 
                  << static_cast<int>(right_result) << ")" << std::endl;
    }
    else
    {
        std::cout << "SetTrackerOffsets: Successfully set right hand tracker offset" << std::endl;
    }
}

void IsaacSimManusTracker::OnSkeletonStream(const SkeletonStreamInfo* skeleton_stream_info)
{
    std::lock_guard<std::mutex> instance_lock(s_instance_mutex);
    if (!s_instance)
    {
        return;
    }

    std::lock_guard<std::mutex> output_lock(s_instance->output_map_mutex);

    for (uint32_t i = 0; i < skeleton_stream_info->skeletonsCount; i++)
    {
        RawSkeletonInfo skeleton_info;
        CoreSdk_GetRawSkeletonInfo(i, &skeleton_info);

        std::vector<SkeletonNode> nodes(skeleton_info.nodesCount);
        skeleton_info.publishTime = skeleton_stream_info->publishTime;
        CoreSdk_GetRawSkeletonData(i, nodes.data(), skeleton_info.nodesCount);

        uint32_t glove_id = skeleton_info.gloveId;

        // Check if glove ID matches any known glove
        bool is_left_glove, is_right_glove;
        {
            std::lock_guard<std::mutex> landscape_lock(s_instance->landscape_mutex);
            is_left_glove = s_instance->left_glove_id && glove_id == *s_instance->left_glove_id;
            is_right_glove = s_instance->right_glove_id && glove_id == *s_instance->right_glove_id;
        }

        if (!is_left_glove && !is_right_glove)
        {
            std::cerr << "Skipping data from unknown glove ID: " << glove_id << std::endl;
            continue;
        }
        

        // Invert wrist transform to match expected coordinate system
        // calculate inverse of quaternion wxyz
        // inverse of { 0.49999997f, -0.49999997f, 0.49999997f, 0.49999997f } is:
        ManusQuaternion quat_inverse = { 0.49999997f, 0.49999997f, -0.49999997f, -0.49999997f };

        std::string prefix = is_left_glove ? "left" : "right";

        // Store position data (3 floats per node: x, y, z)
        std::string pos_key = prefix + "_position";
        s_instance->output_map[pos_key].resize(skeleton_info.nodesCount * 3);

        // Store orientation data (4 floats per node: w, x, y, z)
        std::string orient_key = prefix + "_orientation";
        s_instance->output_map[orient_key].resize(skeleton_info.nodesCount * 4);

        for (uint32_t j = 0; j < skeleton_info.nodesCount; j++)
        {
            const auto& position = nodes[j].transform.position;
            s_instance->output_map[pos_key][j * 3 + 0] = position.x;
            s_instance->output_map[pos_key][j * 3 + 1] = position.y;
            s_instance->output_map[pos_key][j * 3 + 2] = position.z;

            const auto orientation = nodes[j].transform.rotation;
            
            float result_w, result_x, result_y, result_z;
            result_w = orientation.w;
            result_x = orientation.x;
            result_y = orientation.y;
            result_z = orientation.z;

            if(j == 0 || true) // Wrist joint
            {
                // Apply inverse quaternion rotation to match expected coordinate system
                // Quaternion multiplication: orientation * quat_inverse
                // q1 * q2 = [w1*w2 - x1*x2 - y1*y2 - z1*z2,
                //            w1*x2 + x1*w2 + y1*z2 - z1*y2,
                //            w1*y2 - x1*z2 + y1*w2 + z1*x2,
                //            w1*z2 + x1*y2 - y1*x2 + z1*w2]
                float q1_w = orientation.w, q1_x = orientation.x, q1_y = orientation.y, q1_z = orientation.z;
                float q2_w = quat_inverse.w, q2_x = quat_inverse.x, q2_y = quat_inverse.y, q2_z = quat_inverse.z;
                
                result_w = q1_w*q2_w - q1_x*q2_x - q1_y*q2_y - q1_z*q2_z;
                result_x = q1_w*q2_x + q1_x*q2_w + q1_y*q2_z - q1_z*q2_y;
                result_y = q1_w*q2_y - q1_x*q2_z + q1_y*q2_w + q1_z*q2_x;
                result_z = q1_w*q2_z + q1_x*q2_y - q1_y*q2_x + q1_z*q2_w;                
            }  
            
            s_instance->output_map[orient_key][j * 4 + 0] = result_w;
            s_instance->output_map[orient_key][j * 4 + 1] = result_x;
            s_instance->output_map[orient_key][j * 4 + 2] = result_y;
            s_instance->output_map[orient_key][j * 4 + 3] = result_z;
        }
    }
}

void IsaacSimManusTracker::OnLandscapeStream(const Landscape* landscape)
{
    std::lock_guard<std::mutex> instance_lock(s_instance_mutex);
    if (!s_instance)
    {
        return;
    }

    const auto& gloves = landscape->gloveDevices;

    std::lock_guard<std::mutex> landscape_lock(s_instance->landscape_mutex);

    // We only support one left and one right glove
    if (gloves.gloveCount > 2)
    {
        std::cerr << "Invalid number of gloves detected: " << gloves.gloveCount << std::endl;
        return;
    }

    // Extract glove IDs from landscape data
    for (uint32_t i = 0; i < gloves.gloveCount; i++)
    {
        const GloveLandscapeData& glove = gloves.gloves[i];
        if (glove.side == Side::Side_Left)
        {
            s_instance->left_glove_id = glove.id;
        }
        else if (glove.side == Side::Side_Right)
        {
            s_instance->right_glove_id = glove.id;
        }
    }

    if(landscape->users.userCount == 0)
    {
        std::cerr << "No users found in landscape data" << std::endl;
        return;
    }
    s_instance->SetTrackerOffsets(landscape->users.users[0].id);
}

void IsaacSimManusTracker::OnErgonomicsStream(const ErgonomicsStream* ergonomics_stream)
{
    std::lock_guard<std::mutex> instance_lock(s_instance_mutex);
    if (!s_instance)
    {
        return;
    }

    std::lock_guard<std::mutex> output_lock(s_instance->output_map_mutex);

    for (uint32_t i = 0; i < ergonomics_stream->dataCount; i++)
    {
        if (ergonomics_stream->data[i].isUserID)
            continue;

        uint32_t glove_id = ergonomics_stream->data[i].id;

        // Check if glove ID matches any known glove
        bool is_left_glove, is_right_glove;
        {
            std::lock_guard<std::mutex> landscape_lock(s_instance->landscape_mutex);
            is_left_glove = s_instance->left_glove_id && glove_id == *s_instance->left_glove_id;
            is_right_glove = s_instance->right_glove_id && glove_id == *s_instance->right_glove_id;
        }

        if (!is_left_glove && !is_right_glove)
        {
            std::cerr << "Skipping ergonomics data from unknown glove ID: " << glove_id << std::endl;
            continue;
        }

        std::string prefix = is_left_glove ? "left" : "right";
        std::string angle_key = prefix + "_angle";
        s_instance->output_map[angle_key].clear();
        s_instance->output_map[angle_key].reserve(ErgonomicsDataType_MAX_SIZE);

        for (int j = 0; j < ErgonomicsDataType_MAX_SIZE; j++)
        {
            float value = ergonomics_stream->data[i].data[j];
            s_instance->output_map[angle_key].push_back(value);
        }
    }
}

bool IsaacSimManusTracker::send_hand_tracker_data(const std::vector<float>& left_hand_positions,
                                                   const std::vector<float>& left_hand_rotations,
                                                   const std::vector<float>& right_hand_positions,
                                                   const std::vector<float>& right_hand_rotations)
{
    // Validate input sizes
    if (left_hand_positions.empty() || left_hand_rotations.empty() || right_hand_positions.empty() ||
        right_hand_rotations.empty())
    {
        std::cerr << "send_hand_tracker_data: [VALIDATION] empty hand data arrays" << std::endl;
        return false;
    }

    // Calculate number of trackers for each hand (positions are 3 floats per tracker)
    const int left_tracker_count = static_cast<int>(left_hand_positions.size() / 3);
    const int right_tracker_count = static_cast<int>(right_hand_positions.size() / 3);

    // Validate rotation counts (rotations are 4 floats per tracker: w, x, y, z)
    if (left_hand_rotations.size() != left_tracker_count * 4)
    {
        std::cerr << "send_hand_tracker_data: [VALIDATION] left hand rotation data size mismatch (expected "
                  << left_tracker_count * 4 << ", got " << left_hand_rotations.size() << ")" << std::endl;
        return false;
    }

    if (right_hand_rotations.size() != right_tracker_count * 4)
    {
        std::cerr << "send_hand_tracker_data: [VALIDATION] right hand rotation data size mismatch (expected "
                  << right_tracker_count * 4 << ", got " << right_hand_rotations.size() << ")" << std::endl;
        return false;
    }

    // Cache tracker wrist positions for use in GetData
    {
        std::lock_guard<std::mutex> lock(s_instance->tracker_wrist_mutex);
        if (left_tracker_count > 0)
        {
            s_instance->left_tracker_wrist_pos = {
                left_hand_positions[0], left_hand_positions[1], left_hand_positions[2]
            };
        }
        if (right_tracker_count > 0)
        {
            s_instance->right_tracker_wrist_pos = {
                right_hand_positions[0], right_hand_positions[1], right_hand_positions[2]
            };
        }
    }

    // Allocate array for all trackers
    const int total_tracker_count = left_tracker_count + right_tracker_count;
    std::vector<TrackerData> tracker_data_array(total_tracker_count);

    // Configure left hand trackers
    for (int i = 0; i < left_tracker_count; ++i)
    {
        TrackerData& t_Data = tracker_data_array[i];

        // Set tracker ID for left hand
        snprintf(t_Data.trackerId.id, sizeof(t_Data.trackerId.id), "L_Hand_%d", i);

        // Set position
        ManusVec3 position;
        position.x = left_hand_positions[i * 3 + 0];
        position.y = left_hand_positions[i * 3 + 1];
        position.z = left_hand_positions[i * 3 + 2];
        t_Data.position = position;

        // Use incoming tracker rotation directly (don't use glove's wrist orientation)
        ManusQuaternion rotation;
        rotation.w = left_hand_rotations[i * 4 + 0];
        rotation.x = left_hand_rotations[i * 4 + 1];
        rotation.y = left_hand_rotations[i * 4 + 2];
        rotation.z = left_hand_rotations[i * 4 + 3];
        t_Data.rotation = rotation;

        // Set tracking quality
        t_Data.quality = TrackingQuality_Trackable;
        t_Data.trackerType = TrackerType_LeftHand;
        t_Data.trackedPoint = TrackedPoint_Joint;
    }

    // Configure right hand trackers
    for (int i = 0; i < right_tracker_count; ++i)
    {
        TrackerData& t_Data = tracker_data_array[left_tracker_count + i];

        // Set tracker ID for right hand
        snprintf(t_Data.trackerId.id, sizeof(t_Data.trackerId.id), "R_Hand_%d", i);

        // Set position
        ManusVec3 position;
        position.x = right_hand_positions[i * 3 + 0];
        position.y = right_hand_positions[i * 3 + 1];
        position.z = right_hand_positions[i * 3 + 2];
        t_Data.position = position;

        // Use incoming tracker rotation directly (don't use glove's wrist orientation)
        ManusQuaternion rotation;
        rotation.w = right_hand_rotations[i * 4 + 0];
        rotation.x = right_hand_rotations[i * 4 + 1];
        rotation.y = right_hand_rotations[i * 4 + 2];
        rotation.z = right_hand_rotations[i * 4 + 3];
        t_Data.rotation = rotation;

        // Set tracking quality
        t_Data.quality = TrackingQuality_Trackable;
        t_Data.trackerType = TrackerType_RightHand;
        t_Data.trackedPoint = TrackedPoint_Joint;
    }

    // Send trackers to Manus Core
    try
    {
        const SDKReturnCode result = CoreSdk_SendDataForTrackers(tracker_data_array.data(), total_tracker_count);

        if (result != SDKReturnCode::SDKReturnCode_Success)
        {
            char buffer[256];
            snprintf(buffer, sizeof(buffer),
                     "send_hand_tracker_data: failed to send tracker data to Manus Core, error code: %d",
                     static_cast<int>(result));
            std::cerr << buffer << std::endl;
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "send_hand_tracker_data: exception caught - " << e.what() << std::endl;
        return false;
    }
    
    return true;
}

} // namespace input_devices
} // namespace xr
} // namespace isaacsim

// Register the implementation so the C API forwards to it.
ISAACSIM_HANDTRACKER_REGISTER(ManusHandTrackingPlugin)
