#ifndef TRAVERSABILITY_ESTIMATION_ACCUMULATION_PROFILES_HPP
#define TRAVERSABILITY_ESTIMATION_ACCUMULATION_PROFILES_HPP

#include "accumulate_cloud/core/config.hpp"

#include <string>
#include <unordered_set>

namespace elevation_map {

struct AccumulationProfile {
  accumulate_cloud::core::AccumulateCloudConfig config;
  bool supported = false;
};

AccumulationProfile makeAccumulationProfile(const std::string& robot_model);

std::string resolveAccumulationParameterName(const std::unordered_set<std::string>& parameter_names,
                                             const std::string& robot_model, const std::string& relative_name);

} // namespace elevation_map

#endif
