# remap_plugin_objects

reMap plugin that projects segmented object detections into the semantic map
and asserts them in KnowledgeCore: `<detection id> rdf:type <class>`, and
`<object> isOn <object>` for objects standing on each other.

Subscribes to `/depth_registered/camera_info`, `/depth_registered/image_rect`
and `/world/objects/detections` (`segmentation_msgs/SegmentationArray`).

## Parameters

Declared on the reMap manager node:

- `plugin/objects/forget_after` (double, default `10.0`): seconds without a
  detection after which an object is forgotten (and its facts retracted).
- `plugin/objects/class_map` (string, default: the installed
  `share/remap_plugin_objects/config/class_map.yaml`): path to the YAML map
  of detector labels to ontology classes; empty for no map.

## Detector labels and ontology classes

The class asserted for a detection comes from the class map,
[`config/class_map.yaml`](config/class_map.yaml), a list of `label: class`
entries, e.g.:

```yaml
apple: "dbr:Apple"
dining table: "dbr:Table_(furniture)"
```

A label is looked up as is, then normalised (case-insensitive; spaces, `_`
and `-` equivalent; CamelCase split into words): the key `cereal box` matches
`CerealBox`, `cereal_box` and `Cereal-Box`. A label which is not in the map
gets an `oro:` CamelCase class (`dining table` -> `oro:DiningTable`), with a
warning, once per label.

Classes are prefixed names (KnowledgeCore's prefixes: `oro:`, `dbr:`, `cyc:`,
`foaf:`...). Parentheses are fine (`dbr:Table_(furniture)`); full IRIs
(`<https://...>`) are not: KnowledgeCore's statement parser rejects them.
