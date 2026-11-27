// Copyright 2026 PAL Robotics, S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "remap_plugin_objects/class_map.hpp"

#include <yaml-cpp/yaml.h>

#include <cctype>
#include <stdexcept>
#include <string>

namespace remap
{
namespace plugins
{
namespace
{
bool isUpper(char c) {return std::isupper(static_cast<unsigned char>(c));}
bool isLower(char c) {return std::islower(static_cast<unsigned char>(c));}
bool isDigit(char c) {return std::isdigit(static_cast<unsigned char>(c));}
bool isAlnum(char c) {return std::isalnum(static_cast<unsigned char>(c));}

void load(const YAML::Node & root, ClassMap & map, const std::string & source)
{
  if (root.IsNull()) {
    return;  // empty file
  }
  if (!root.IsMap()) {
    throw std::runtime_error(source + ": expected a map of 'label: class' entries");
  }
  for (const auto & entry : root) {
    const auto label = entry.first.as<std::string>();
    if (!entry.second.IsScalar()) {
      throw std::runtime_error(source + ": the class of '" + label + "' is not a string");
    }
    const auto cls = entry.second.as<std::string>();
    if (cls.empty() || cls.find_first_of(" \t\n") != std::string::npos) {
      throw std::runtime_error(
              source + ": invalid class '" + cls + "' for '" + label + "'");
    }
    map.add(label, cls);
  }
}
}  // namespace

void ClassMap::loadFile(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  load(root, *this, path);
}

void ClassMap::loadString(const std::string & yaml)
{
  YAML::Node root;
  try {
    root = YAML::Load(yaml);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(std::string("class map: ") + e.what());
  }
  load(root, *this, "class map");
}

void ClassMap::add(const std::string & label, const std::string & cls)
{
  exact_[label] = cls;
  normalised_[normalise(label)] = cls;
}

std::string ClassMap::lookup(const std::string & label, bool * first_unknown)
{
  if (first_unknown) {
    *first_unknown = false;
  }
  auto it = exact_.find(label);
  if (it != exact_.end()) {
    return it->second;
  }
  it = normalised_.find(normalise(label));
  if (it != normalised_.end()) {
    return it->second;
  }
  const bool inserted = unknown_.insert(label).second;
  if (first_unknown) {
    *first_unknown = inserted;
  }
  return fallback(label);
}

std::string ClassMap::normalise(const std::string & label)
{
  // split into words: on any non alphanumeric character, and at CamelCase
  // boundaries ("cerealBox", "CerealBox", "TVRemote" -> "TV Remote")
  std::string out;
  bool pending_space = false;
  for (size_t i = 0; i < label.size(); ++i) {
    const char c = label[i];
    if (!isAlnum(c)) {
      pending_space = !out.empty();
      continue;
    }
    if (isUpper(c) && i > 0) {
      const char prev = label[i - 1];
      const bool next_lower = i + 1 < label.size() && isLower(label[i + 1]);
      if (isLower(prev) || isDigit(prev) || (isUpper(prev) && next_lower)) {
        pending_space = !out.empty();
      }
    }
    if (pending_space) {
      out += ' ';
      pending_space = false;
    }
    out += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return out;
}

std::string ClassMap::fallback(const std::string & label)
{
  const auto words = normalise(label);
  std::string name;
  bool capitalise = true;
  for (const char c : words) {
    if (c == ' ') {
      capitalise = true;
      continue;
    }
    name += capitalise ? static_cast<char>(std::toupper(static_cast<unsigned char>(c))) : c;
    capitalise = false;
  }
  if (name.empty()) {
    return "owl:Thing";
  }
  if (isDigit(name[0])) {
    name = "Class" + name;
  }
  return "oro:" + name;
}
}  // namespace plugins
}  // namespace remap
