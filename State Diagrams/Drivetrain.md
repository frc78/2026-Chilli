Drive State

```mermaid
stateDiagram-v2
    [*] --> FieldCentric

    FieldCentric --> CrossBump: crossBump button pressed
    FieldCentric --> XBrake: xBrake button pressed
    FieldCentric --> AlignToTower: alignToTower button pressed

    CrossBump --> FieldCentric: crossBump button released
    XBrake --> FieldCentric: xBrake button released
    AlignToTower --> FieldCentric: alignToTower button released
```

| State | Drive Behavior | Rotation Behavior |
| --- | --- | --- |
| FieldCentric | Field-centric translation, slow mode via RT | Manual rotation, auto-slows when Shooter firing in own zone |
| OrientToHub | Field-centric translation, slow mode via RT | Auto-aims at hub or nearest feed pose |
| CrossBump | Field-centric translation, slow mode via RT | Snaps to nearest 45-degree offset heading |
| XBrake | Wheels locked in X pattern | None |
| AlignToTower | Auto-drives to nearest pre-climb pose, then climb pose | Auto-aligns to climb pose heading |

Note: `OrientToHub` exists in code but the transition from `FieldCentric` is currently commented out (unreachable).
