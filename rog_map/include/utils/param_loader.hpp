/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <utils/common_lib.hpp>

#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <algorithm>
#include <vector>

namespace rog_map {

    /**
     * Small helper that maps the ROS1 style parameter reading of ROG-Map onto
     * ROS2 node parameters.
     *
     * Parameters are namespaced the same way as in ROS1, but ROS2 parameter
     * names are dot separated instead of slash separated, i.e. the ROS1
     * parameter "rog_map/raycasting/p_hit" becomes "rog_map.raycasting.p_hit".
     * In a ROS2 parameter file the same parameter is written as
     *
     *   /**:
     *     ros__parameters:
     *       rog_map:
     *         raycasting:
     *           p_hit: 0.9
     *
     * All parameters are declared on the node with their default value, so a
     * missing parameter simply keeps the default (and is reported as such).
     */
    class ParamLoader {
    public:
        ParamLoader(const rclcpp::Node::SharedPtr &nh, std::string name_space = "")
                : nh_(nh), name_space_(std::move(name_space)) {
            while (!name_space_.empty() && name_space_.back() == '.') {
                name_space_.pop_back();
            }
            if (!nh_) {
                return;
            }
            /// Includes both the arguments of the node and the global ROS
            /// arguments, i.e. parameters coming from --params-file files.
            for (const auto &p: nh_->get_node_parameters_interface()->get_parameter_overrides()) {
                overrides_.insert(p.first);
            }
        }

        const std::string &nameSpace() const { return name_space_; }

        std::string fullName(const std::string &name) const {
            if (name_space_.empty()) {
                return name;
            }
            if (name.empty()) {
                return name_space_;
            }
            return name_space_ + "." + name;
        }

        bool wasOverridden(const std::string &full_name) const {
            return overrides_.count(full_name) > 0;
        }

        template<class T>
        void load(const std::string &name, T &param_value,
                  const T &default_value = T{}, bool required = false) {
            const std::string full = fullName(name);
            try {
                if (!nh_->has_parameter(full)) {
                    declare(full, param_value, default_value);
                } else {
                    param_value = get<T>(full);
                }
            } catch (const std::exception &e) {
                throwTypeError(full, e.what());
            }
            report(full, param_value, required);
        }

        template<class T>
        void load(const std::string &name, std::vector<T> &param_value,
                  const std::vector<T> &default_value = std::vector<T>{}, bool required = false) {
            const std::string full = fullName(name);
            try {
                if (!nh_->has_parameter(full)) {
                    /// rclcpp only knows integer (int64) and double arrays, so a
                    /// vector<int> default is declared as a vector<int64_t>.
                    if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>) {
                        std::vector<int64_t> converted(default_value.size());
                        std::copy(default_value.begin(), default_value.end(), converted.begin());
                        const auto raw = nh_->declare_parameter<std::vector<int64_t>>(full, converted);
                        param_value.assign(raw.begin(), raw.end());
                    } else if constexpr (std::is_floating_point_v<T>) {
                        const auto raw = nh_->declare_parameter<std::vector<double>>(full, default_value);
                        param_value.assign(raw.begin(), raw.end());
                    } else {
                        param_value = nh_->declare_parameter<std::vector<T>>(full, default_value);
                    }
                } else if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>) {
                    const auto raw = nh_->get_parameter(full).as_integer_array();
                    param_value.assign(raw.begin(), raw.end());
                } else if constexpr (std::is_floating_point_v<T>) {
                    const auto raw = nh_->get_parameter(full).as_double_array();
                    param_value.assign(raw.begin(), raw.end());
                } else {
                    param_value = nh_->get_parameter(full).get_value<std::vector<T>>();
                }
            } catch (const std::exception &e) {
                throwTypeError(full, e.what());
            }
            report(full, param_value, required);
        }

        /**
         * Declare a parameter (if not yet declared) and read its current value.
         * Mostly useful for parameters that are changed at runtime.
         */
        template<class T>
        T declareAndGet(const std::string &name, const T &default_value) {
            const std::string full = fullName(name);
            if (!nh_->has_parameter(full)) {
                return nh_->declare_parameter<T>(full, default_value);
            }
            return nh_->get_parameter(full).get_value<T>();
        }

    private:
        template<class T>
        void declare(const std::string &full, T &value, const T &default_value) {
            /// ROS2 has no float parameter type, floats are stored as double.
            if constexpr (std::is_same_v<T, float>) {
                value = static_cast<float>(
                        nh_->declare_parameter<double>(full, static_cast<double>(default_value)));
            } else {
                value = nh_->declare_parameter<T>(full, default_value);
            }
        }

        template<class T>
        T get(const std::string &full) {
            if constexpr (std::is_same_v<T, float>) {
                return static_cast<float>(nh_->get_parameter(full).get_value<double>());
            } else {
                return nh_->get_parameter(full).get_value<T>();
            }
        }

        template<class T>
        void report(const std::string &full, const T &value, bool required) {
            if (wasOverridden(full)) {
                if constexpr (std::is_same_v<T, bool>) {
                    std::cout << "\033[0;32m -- [ROG Param] Loaded " << full << ": "
                              << (value ? "true" : "false") << "\033[0;0m" << std::endl;
                } else {
                    std::cout << "\033[0;32m -- [ROG Param] Loaded " << full << ": "
                              << value << "\033[0;0m" << std::endl;
                }
            } else {
                std::cout << "\033[0;33m -- [ROG Param] " << full
                          << " not set, use default: " << value << "\033[0;0m" << std::endl;
                if (required) {
                    throw std::invalid_argument("Required param " + full + " not found");
                }
            }
        }

        [[noreturn]] static void throwTypeError(const std::string &full, const std::string &what) {
            std::ostringstream oss;
            oss << " -- [ROG Param] Failed to load parameter '" << full << "': " << what
                << "\n -- [ROG Param] ROS2 is strict about parameter types; e.g. write 50.0 "
                   "instead of 50 for a floating point parameter, or [1, 2] instead of [1.0, 2.0] "
                   "for an integer array.";
            throw std::invalid_argument(oss.str());
        }

        rclcpp::Node::SharedPtr nh_;
        std::string name_space_;
        std::set<std::string> overrides_;
    };

} // namespace rog_map
