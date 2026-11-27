^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package remap_plugin_objects
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-11-27)
------------------
* Back-project each depth image with the camera pose at its stamp
  The camera pose was the latest TF, not the one when the image was taken:
  while the head moves, every object is smeared along the motion and its
  region grows (and spurious isOn/bounding-box relations follow). Look the
  pose up at the image's stamp (waiting up to 100 ms for TF), and skip the
  frame if it is not available.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

0.4.0 (2026-11-27)
------------------
* class_map: all 80 COCO classes, from oro 2.8's cocoClass annotations
  wine glass -> dbr:Wine_glass (dbr:Glass\_(drinkware) is deprecated in oro);
  dbr:Chair now matches oro's class (same https IRI as the other dbr: classes).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* objects: map detector labels to ontology classes (plugin/objects/class_map)
  The detector's class_id was asserted verbatim: "apple" became oro:apple,
  which matches nothing in oro, and "dining table" broke the statement.
  - config/class_map.yaml (installed): `label: class` entries, e.g.
  `dining table: "dbr:Table\_(furniture)"`; filled with the 27 COCO classes
  annotated with oro:cocoClass in oro.owl, and the GodotSim labels.
  - parameter plugin/objects/class_map: the map's path (default: the
  installed file; empty: no map).
  - lookup: exact label, then normalised (case-insensitive; spaces, _ and -
  equivalent; CamelCase split). Unknown labels get an oro: CamelCase class
  (oro:DiningTable), with a warning once per label.
  - the mapped class is the entity type: used to add and to retract the
  rdf:type fact.
  - ClassMap is a small ROS-free library, with a gtest.
  - README with the parameters.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

* objects: map detector labels to ontology classes (plugin/objects/class_map)
  The detector's class_id was asserted verbatim (`obj rdf:type apple` ->
  oro:apple, matching nothing in oro; "dining table" broke the statement).
  Labels are now looked up in a YAML label -> class map
  (config/class_map.yaml, installed; e.g. `dining table:
  "dbr:Table_(furniture)"`), as is then normalised (case, spaces/_/-,
  CamelCase). Unknown labels get an oro: CamelCase class (oro:DiningTable),
  with a warning once per label. The mapped class is used for both adding
  and retracting the rdf:type fact.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>

0.3.0 (2026-11-27)
------------------
* objects: forgetting timeout parameter (plugin/objects/forget_after)
  Objects were retracted 1 s after their last detection (Entity::checkTime's
  default): with depth/segmentation at ~1.5 Hz, or a busy executor, they
  flapped in the KB. Default changed to 10.0 s.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* fix: camera info never stored (uninitialised flag); 32FC1 depth read as uint16
  - camera_info_initialized\_ was only initialised by the two-argument
  constructor, but pluginlib uses the default one: with a garbage 'true' the
  intrinsics and the camera frame were never stored, and every frame failed
  with lookupTransform("map", "").
  - 32FC1 depth images (metres, e.g. from GodotSim) were read with
  at<uint16_t>: read them as float, skip non-finite values.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

0.2.3 (2026-10-06)
------------------
* compat lyrical and cleanup CMakeLists
  - use ament_auto, drop ament_target_dependencies
  - explicitly find and link OpenCV and PCL
  - declare remap_regions_register, sensor_msgs, tf2_geometry_msgs deps
  - use .hpp headers for tf2/message_filters/cv_bridge (drops humble)
  - pass rclcpp::QoS to message_filters subscribe on Kilted+
  Co-Authored-By: Claude Opus 5.5 (1M context) <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

0.2.2 (2026-02-18)
------------------
* jazzy compat
  cv_bridge.h -> cv_bridge.hpp on jazzy
* removed pcl_ros dependency
* Contributors: Lorenzo Ferrini, Séverin Lemaignan

0.2.1 (2025-10-13)
------------------
* Fix ament_auto warning about headers install destination
* Contributors: Noel Jimenez

0.2.0 (2025-04-07)
------------------
* moved remap_entity to this package
* general clean up (including pleasing almighty linters)
* wip
* making linters happy
* managing relationships
* supporting 32 bits encoding
* Contributors: Lorenzo Ferrini, lorenzoferrini

0.1.0 (2025-02-24)
------------------
* making linters happy
* first commit
* Initial commit
* Contributors: Lorenzo Ferrini, lorenzoferrini
