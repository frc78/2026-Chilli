Aiming & Shooting States

# Shooter

```mermaid
stateDiagram-v2
    Still --> Firing: Shoot button  pressed 
    Firing --> Clearing: Shoot button released
    Clearing --> Still: .5 seconds elapsed
    SysIdIdle --> SysIdQuasistaticForward
    SysIdQuasistaticForward --> SysIdQuasistaticReverse
    SysIdQuasistaticReverse --> SysIdDynamicForward
    SysIdDynamicForward --> SysIdDynamicReverse
    SysIdDynamicReverse --> SysIdIdle
```

