#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include <yw_robot_msgs/msg/robot_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

/** @brief Validate complete joint samples and reorder them into configured motor order. */
class JointStateAdapter
{
public:
    /** @brief Cache the configured motor indices once at startup. */
    explicit JointStateAdapter(const std::vector<std::string> &names) : source_indices(names.size())
    {
        for (size_t index = 0; index < names.size(); ++index)
            if (names[index].empty() || !joint_indices.emplace(names[index], index).second)
                throw std::invalid_argument("joint_names must be nonempty and unique");
    }

    /** @brief Copy position, velocity and effort only after validating every joint. */
    bool Update(const sensor_msgs::msg::JointState &msg, yw_robot_msgs::msg::RobotState &state)
    {
        const size_t count = source_indices.size();
        if (state.motor_state.size() != count || msg.name.size() != count || msg.position.size() != count ||
            msg.velocity.size() != count || msg.effort.size() != count) return false;

        const auto valid = [](double value) {
            return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
        };
        std::fill(source_indices.begin(), source_indices.end(), count);
        for (size_t index = 0; index < count; ++index)
        {
            const auto joint = joint_indices.find(msg.name[index]);
            if (joint == joint_indices.end() || source_indices[joint->second] != count ||
                !valid(msg.position[index]) || !valid(msg.velocity[index]) || !valid(msg.effort[index]))
                return false;
            source_indices[joint->second] = index;
        }
        for (size_t motor_index = 0; motor_index < count; ++motor_index)
        {
            const auto index = source_indices[motor_index];
            auto &motor = state.motor_state[motor_index];
            motor.q = static_cast<float>(msg.position[index]);
            motor.dq = static_cast<float>(msg.velocity[index]);
            motor.tau_est = static_cast<float>(msg.effort[index]);
        }
        return true;
    }

private:
    std::unordered_map<std::string, size_t> joint_indices;
    std::vector<size_t> source_indices;
};