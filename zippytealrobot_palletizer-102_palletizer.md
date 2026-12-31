# Model zippytealrobot:palletizer-102:palletizer

Packs boxes from the pick-station onto the pallet in a
configurable pattern.

## Configuration

The following attribute template can be used to configure
this model:

```json
{
  "columns": <int>,
  "rows": <int>,
  "layers": <int>,
  "box_height_mm": <float>
}
```

### Attributes

The following attributes are available for this model:

| Name | Type | Inclusion | Description |
|------|------|-----------|-------------|
| `columns` | int | Required | Boxes across the pallet, positive whole number |
| `rows` | int | Required | Boxes deep, positive whole number |
| `layers` | int | Required | Stacked layers, positive whole number |
| `box_height_mm` | float | Required | Box height in millimeters, greater than zero |

### Example Configuration

```json
{
  "columns": 2,
  "rows": 2,
  "layers": 2,
  "box_height_mm": 100
}
```

## DoCommand

This model is driven through `DoCommand`. Every command names its
verb with the `command` key.

| Verb | Does | Answers |
|------|------|---------|
| `status` | Reports resolved resources and packed box count | `{"resources": {...}, "boxes_packed": <int>}` |
| `clear` | Empties the pallet, scene, and internal record | `{"cleared": true}` |
| `pick` | Picks the next box off the pick-station | `{"picked": true}` |
| `place` | Picks and places one box in the next slot | `{"slot": <int>}` |
| `pack` | Packs the whole pattern, starting from empty | `{"placed": <int>}` |

An unrecognized verb answers `{"error": "unknown command: <verb>"}`.

### Example DoCommand

```json
{
  "command": "pack"
}
```