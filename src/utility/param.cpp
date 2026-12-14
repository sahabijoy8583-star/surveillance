#include <Drishti/utility/param.hpp>

static std::string trim(const std::string& s) {
    auto start = std::find_if_not(s.begin(), s.end(), [](unsigned char ch) { return std::isspace(ch); });
    auto end = std::find_if_not(s.rbegin(), s.rend(), [](unsigned char ch) { return std::isspace(ch); }).base();
    return (start < end ? std::string(start, end) : std::string());
}

Param::Result load_params(Param& param, const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        std::cerr << "load_params: could not open parameter file: " << file_path << "\n";
        return Param::Result::ConnectionError;
    }

    std::string line;
    while (std::getline(file, line)) {
        size_t comment_pos = line.find_first_of("#");
        if (comment_pos != std::string::npos) line = line.substr(0, comment_pos);

        line = trim(line);
        if (line.empty()) continue;

        std::replace(line.begin(), line.end(), '=', ' ');
        std::istringstream iss(line);

        std::string key, val_str;
        if (!(iss >> key >> val_str)) continue;

        ParamType type;

        if (val_str.find('.') != std::string::npos || val_str.find('e') != std::string::npos) {
            type = Param::FloatParam{
                .name = key,
                .value = std::stof(val_str),
            };
        } else {
            type = Param::IntParam{
                .name = key,
                .value = std::stoi(val_str),
            };
        }

        Param::Result res = update_param(param, type);
        if (res != Param::Result::Success) {
            std::cerr << "load_params: set param: " << key << " failed\n";
            return res;
        }
    }

    return Param::Result::Success;
}

Param::Result update_param(const Param& param, const ParamType& type) {
    Param::Result upd_res = std::visit(overload {
        [&](const Param::IntParam& item) {
            std::cout << "update_param: setting int param: " << item.name << " = " << item.value << "....\n";
            return param.set_param_int(item.name, item.value);
        },

        [&](const Param::FloatParam& item) {
            std::cout << "update_param: setting float param: " << item.name << " = " << item.value << "....\n";
            return param.set_param_float(item.name, item.value);
        },

        [&](const Param::CustomParam& item) {
            std::cout << "update_param: setting custom param: " << item.name << " = " << item.value << "....\n";
            return param.set_param_custom(item.name, item.value);
        }
    }, type);

    if (upd_res != Param::Result::Success) {
        std::cerr << "update_param: param set failed\n";
        return upd_res;
    }

    return Param::Result::Success;
}
