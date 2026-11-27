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

#ifndef REMAP_PLUGIN_OBJECTS__CLASS_MAP_HPP_
#define REMAP_PLUGIN_OBJECTS__CLASS_MAP_HPP_

#include <map>
#include <set>
#include <string>

namespace remap
{
namespace plugins
{
/**
 * Maps the labels of an object detector (e.g. COCO's "dining table", or
 * GodotSim's "CerealBox") to ontology classes (e.g. "dbr:Table_(furniture)").
 *
 * A label is looked up as is, then normalised (see normalise()). A label
 * which is not in the map gets an `oro:` CamelCase class ("dining table" ->
 * "oro:DiningTable").
 */
class ClassMap
{
public:
  ClassMap() = default;

  /// Load a `label: class` YAML map. Throws std::runtime_error on failure.
  void loadFile(const std::string & path);
  /// Same, from a YAML string.
  void loadString(const std::string & yaml);

  void add(const std::string & label, const std::string & cls);

  /**
   * The class of a label. If `first_unknown` is not null, it is set to true
   * when the label is not in the map and is looked up for the first time
   * (to warn once per unknown label).
   */
  std::string lookup(const std::string & label, bool * first_unknown = nullptr);

  size_t size() const {return exact_.size();}

  /// lower case words separated by single spaces: "CerealBox", "cereal box",
  /// "cereal_box", "Cereal-Box" -> "cereal box"
  static std::string normalise(const std::string & label);
  /// the class used for unknown labels: "dining table" -> "oro:DiningTable"
  static std::string fallback(const std::string & label);

private:
  std::map<std::string, std::string> exact_;
  std::map<std::string, std::string> normalised_;
  std::set<std::string> unknown_;
};
}  // namespace plugins
}  // namespace remap
#endif  // REMAP_PLUGIN_OBJECTS__CLASS_MAP_HPP_
