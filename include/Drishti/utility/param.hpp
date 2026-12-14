#pragma once

#include <variant>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cctype>
#include <plugins/param/param.hpp>

using namespace mavsdk;

using ParamType = std::variant<
    Param::IntParam,
    Param::FloatParam,
    Param::CustomParam
>;

template<class... Ts> struct overload : Ts... { using Ts::operator()...; };
template<class... Ts> overload(Ts...) -> overload<Ts...>;

Param::Result load_params(const Param& param, const std::string& file_path);
Param::Result update_param(const Param& param, const ParamType& type);
