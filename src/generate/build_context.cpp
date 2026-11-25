#include "navcat/generate.h"

namespace navcat {

void BuildContext::info(std::string message) { logs.push_back({BuildContextLogType::INFO, std::move(message)}); }

void BuildContext::warn(std::string message) { logs.push_back({BuildContextLogType::WARNING, std::move(message)}); }

void BuildContext::error(std::string message) { logs.push_back({BuildContextLogType::ERROR, std::move(message)}); }

} // namespace navcat
