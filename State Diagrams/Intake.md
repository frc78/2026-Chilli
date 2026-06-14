```mermaid
stateDiagram-v2
    Retracted
    Intaking
    Compacting
    Retracted --> Intaking: Intake button pressed
    Retracted --> Jostling: Indexer indexing
    Intaking --> Jostling: Indexer indexing
    Jostling --> Intaking: Indexer not indexing
    Compacting --> Intaking: Indexer not indexing
    Jostling --> Compacting: 1 second
    Intaking --> Retracted: Retract button pressed
```