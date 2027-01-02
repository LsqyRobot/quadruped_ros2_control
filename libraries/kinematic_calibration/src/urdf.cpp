#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

#include "kinematic_calibration/model.hpp"

namespace kinematic_calibration {
namespace {

using Element = tinyxml2::XMLElement;

std::string required(const Element* node, const char* attribute) {
    const char* value = node ? node->Attribute(attribute) : nullptr;
    if (!value || !*value) throw std::invalid_argument(std::string("missing URDF field: ") + attribute);
    return value;
}

const Element* unique(const Element* node, const char* tag) {
    const auto* e = node->FirstChildElement(tag);
    if (e && e->NextSiblingElement(tag)) throw std::invalid_argument(std::string("duplicate URDF element: ") + tag);
    return e;
}

template <int N>
Eigen::Matrix<double, N, 1> numbers(const std::string& text) {
    std::istringstream in(text);
    in.imbue(std::locale::classic());
    Eigen::Matrix<double, N, 1> result;
    for (int i = 0; i < N; ++i)
        if (!(in >> result[i]) || !std::isfinite(result[i])) throw std::invalid_argument("bad URDF number: " + text);
    std::string extra;
    if (in >> extra) throw std::invalid_argument("extra URDF numbers: " + text);
    return result;
}

Vec3 vectorOrZero(const Element* node, const char* key) { return node && node->Attribute(key) ? numbers<3>(node->Attribute(key)) : Vec3::Zero(); }

}  // namespace

Model Model::urdf(const std::string& xml, const std::string& base, const std::string& tip, const Tool& tool) {
    tinyxml2::XMLDocument doc;
    if (xml.find('\0') != std::string::npos || doc.Parse(xml.c_str(), xml.size()) != tinyxml2::XML_SUCCESS) throw std::invalid_argument("invalid URDF XML");
    const auto* robot = doc.RootElement();
    if (!robot || std::string(robot->Name()) != "robot" || robot->NextSiblingElement()) throw std::invalid_argument("expected one <robot>");
    std::set<std::string> links, joints;
    for (auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
        const auto name = required(link, "name");
        if (!links.insert(name).second) throw std::invalid_argument("duplicate link: " + name);
    }
    if (!links.count(base) || !links.count(tip) || base == tip) throw std::invalid_argument("invalid base/tip selection");
    std::map<std::string, const Element*> incoming;
    std::map<std::string, std::string> parent;
    for (auto* node = robot->FirstChildElement("joint"); node; node = node->NextSiblingElement("joint")) {
        const auto name = required(node, "name");
        if (!joints.insert(name).second) throw std::invalid_argument("duplicate joint: " + name);
        const auto from = required(unique(node, "parent"), "link");
        const auto to = required(unique(node, "child"), "link");
        if (!links.count(from) || !links.count(to)) throw std::invalid_argument("missing link at joint: " + name);
        if (!incoming.emplace(to, node).second) throw std::invalid_argument("multiple parents: " + to);
        parent[to] = from;
    }
    if (incoming.size() + 1 != links.size()) throw std::invalid_argument("URDF must have a single root");
    std::set<std::string> visited;
    for (auto current : links) {
        std::set<std::string> path;
        while (!visited.count(current) && parent.count(current)) {
            if (!path.insert(current).second) throw std::invalid_argument("cycle in URDF at " + current);
            current = parent.at(current);
        }
        visited.insert(path.begin(), path.end());
    }

    std::vector<Segment> chain;
    for (auto link = tip; link != base; link = parent.at(link)) {
        if (!incoming.count(link)) throw std::invalid_argument("tip is not a descendant of base");
        const auto* node = incoming.at(link);
        Segment segment;
        auto& joint = segment.row.joint;
        joint.name = required(node, "name");
        const auto type = required(node, "type");
        if (node->FirstChildElement("mimic")) throw std::invalid_argument("mimic joint on selected chain: " + joint.name);
        if (type == "revolute" || type == "continuous")
            joint.kind = Kind::Revolute;
        else if (type == "prismatic")
            joint.kind = Kind::Prismatic;
        else if (type == "fixed")
            joint.kind = Kind::Fixed;
        else
            throw std::invalid_argument("unsupported joint on selected chain: " + joint.name);

        const auto* origin = unique(node, "origin");
        segment.origin = pose(vectorOrZero(origin, "xyz"), vectorOrZero(origin, "rpy"));
        if (joint.kind != Kind::Fixed) {
            if (const auto* axis = unique(node, "axis")) segment.axis = numbers<3>(required(axis, "xyz"));
            if (!std::isfinite(segment.axis.norm()) || segment.axis.norm() < 1e-12) throw std::invalid_argument("invalid axis: " + joint.name);
            segment.axis.normalize();
            const auto* limit = unique(node, "limit");
            if (type != "continuous" && limit && (limit->Attribute("lower") || limit->Attribute("upper"))) {
                joint.lower = numbers<1>(required(limit, "lower"))[0];
                joint.upper = numbers<1>(required(limit, "upper"))[0];
            }
        }
        chain.push_back(segment);
    }
    std::reverse(chain.begin(), chain.end());
    return Model(Convention::UrdfPoe, std::move(chain), tool, Pose::Identity(), Pose::Identity());
}

}  // namespace kinematic_calibration
