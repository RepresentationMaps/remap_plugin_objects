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

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "remap_plugin_objects/class_map.hpp"

using remap::plugins::ClassMap;

TEST(ClassMap, Normalise)
{
  EXPECT_EQ(ClassMap::normalise("CerealBox"), "cereal box");
  EXPECT_EQ(ClassMap::normalise("cereal box"), "cereal box");
  EXPECT_EQ(ClassMap::normalise("cereal_box"), "cereal box");
  EXPECT_EQ(ClassMap::normalise("Cereal-Box"), "cereal box");
  EXPECT_EQ(ClassMap::normalise("  dining   table "), "dining table");
  EXPECT_EQ(ClassMap::normalise("cerealBox"), "cereal box");
  EXPECT_EQ(ClassMap::normalise("TVRemote"), "tv remote");
  EXPECT_EQ(ClassMap::normalise("tv"), "tv");
  EXPECT_EQ(ClassMap::normalise("TV"), "tv");
  EXPECT_EQ(ClassMap::normalise("Box2Go"), "box2 go");
  EXPECT_EQ(ClassMap::normalise(""), "");
}

TEST(ClassMap, Fallback)
{
  EXPECT_EQ(ClassMap::fallback("dining table"), "oro:DiningTable");
  EXPECT_EQ(ClassMap::fallback("CerealBox"), "oro:CerealBox");
  EXPECT_EQ(ClassMap::fallback("cereal_box"), "oro:CerealBox");
  EXPECT_EQ(ClassMap::fallback("apple"), "oro:Apple");
  EXPECT_EQ(ClassMap::fallback("7up can"), "oro:Class7upCan");
  EXPECT_EQ(ClassMap::fallback("(?)"), "owl:Thing");
}

TEST(ClassMap, Lookup)
{
  ClassMap map;
  map.loadString(
    "apple: \"dbr:Apple\"\n"
    "dining table: \"dbr:Table_(furniture)\"\n"
    "cereal box: oro:CerealBox\n"
    "Tv: \"dbr:Television\"\n");
  EXPECT_EQ(map.size(), 4u);

  bool first_unknown = true;
  EXPECT_EQ(map.lookup("apple", &first_unknown), "dbr:Apple");
  EXPECT_FALSE(first_unknown);
  EXPECT_EQ(map.lookup("Apple"), "dbr:Apple");
  EXPECT_EQ(map.lookup("dining table"), "dbr:Table_(furniture)");
  EXPECT_EQ(map.lookup("dining_table"), "dbr:Table_(furniture)");
  EXPECT_EQ(map.lookup("DiningTable"), "dbr:Table_(furniture)");
  EXPECT_EQ(map.lookup("CerealBox"), "oro:CerealBox");
  EXPECT_EQ(map.lookup("cereal-box"), "oro:CerealBox");
  EXPECT_EQ(map.lookup("Tv"), "dbr:Television");
  EXPECT_EQ(map.lookup("TV"), "dbr:Television");

  // unknown labels: oro: CamelCase, flagged the first time only
  EXPECT_EQ(map.lookup("teddy bear", &first_unknown), "oro:TeddyBear");
  EXPECT_TRUE(first_unknown);
  EXPECT_EQ(map.lookup("teddy bear", &first_unknown), "oro:TeddyBear");
  EXPECT_FALSE(first_unknown);
  // a different spelling of an unknown label is warned about separately
  EXPECT_EQ(map.lookup("TeddyBear", &first_unknown), "oro:TeddyBear");
  EXPECT_TRUE(first_unknown);
}

TEST(ClassMap, ExactBeforeNormalised)
{
  ClassMap map;
  map.add("Mouse", "dbr:Mouse");          // the animal, say
  map.add("mouse", "dbr:Computer_mouse");  // same normalised key: wins
  EXPECT_EQ(map.lookup("Mouse"), "dbr:Mouse");
  EXPECT_EQ(map.lookup("mouse"), "dbr:Computer_mouse");
  EXPECT_EQ(map.lookup("MOUSE"), "dbr:Computer_mouse");
}

TEST(ClassMap, InvalidMaps)
{
  ClassMap map;
  EXPECT_THROW(map.loadString("- apple\n- banana\n"), std::runtime_error);
  EXPECT_THROW(map.loadString("apple: dbr:Apple\nbanana: [a, b]\n"), std::runtime_error);
  EXPECT_THROW(map.loadString("dining table: dining table\n"), std::runtime_error);
  EXPECT_THROW(map.loadString("apple: {\n"), std::runtime_error);
  EXPECT_THROW(map.loadFile("/nonexistent/class_map.yaml"), std::runtime_error);
  EXPECT_NO_THROW(map.loadString(""));
  EXPECT_NO_THROW(map.loadString("# only a comment\n"));
}

TEST(ClassMap, InstalledFile)
{
  ClassMap map;
  ASSERT_NO_THROW(map.loadFile(CLASS_MAP_FILE));
  EXPECT_EQ(map.lookup("dining table"), "dbr:Table_(furniture)");
  EXPECT_EQ(map.lookup("orange"), "dbr:Orange_(fruit)");
  // GodotSim labels
  for (const auto & label : {"Apple", "Banana", "Book", "Bowl", "CerealBox", "Croissant",
      "Kiwi", "Lemon", "Mug", "Vase", "Table"})
  {
    bool first_unknown = false;
    const auto cls = map.lookup(label, &first_unknown);
    EXPECT_FALSE(first_unknown) << label << " -> " << cls;
  }
  EXPECT_EQ(map.lookup("Table"), "dbr:Table_(furniture)");
  EXPECT_EQ(map.lookup("CerealBox"), "oro:CerealBox");
}
