# Indexer states

## Spindexer

| State            | Live Floor | Feeder  |
|------------------|------------|---------|
| Still            | Off        | Off     |
| Waiting to Shoot | Off        | Off     |
| Indexing         | Forward    | Forward |
| Outtaking        | Reverse    | Off     |


```mermaid
stateDiagram-v2
    Still
    Indexing
    WaitingToShoot
    Outtaking
    Still --> WaitingToShoot: Shooter Firing
    WaitingToShoot --> Indexing: Shooter and drivetrain ready
    Indexing --> Still: Shooter not firing
    Indexing --> WaitingToShoot: Shooter and drivetrain not ready
    Still --> Outtaking: Outtake button pressed
    Outtaking --> Still: Outtake button released
    WaitingToShoot --> Still: Shooter not firing
```