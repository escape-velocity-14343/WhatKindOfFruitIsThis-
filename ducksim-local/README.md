# DuckSim and TeamCode

1. Run `pwsh -File ducksim-local/setup.ps1` from the checkout root to prepare FTCLib for the desktop adapter.
2. Run `pwsh -File DuckSim/scripts/build.ps1 -Test -Package` with JDK 25 or newer.
3. Extract `DuckSim/build/DuckSim-Windows.zip`. In DuckSim, choose **Code → Open project** and select this checkout. The routine dropdown switches between **Auto_RED** and **AutoRed3Tip**.

The simulator compiles saved TeamCode on each run. See [DuckSim](../DuckSim/README.md) for simulator controls and field setup.
