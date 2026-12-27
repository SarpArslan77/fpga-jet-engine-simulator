
#* sim_model/aircraft_engine_simulator_results.py

#* ======= Libraries =======
# ------- Natives. -------
from dataclasses import dataclass

# ------- Externals. -------
from numpy import float64, int64
from numpy.typing import NDArray


#* ======= Aircraft Engine Simulators Output Dataclass =======
@dataclass(frozen = True, slots = True)
class AircraftEngineSimulatorResults:
    #TODO AD
    fuel_flow: NDArray[float64 | int64]
    speed: NDArray[float64 | int64]
    pressure: NDArray[float64 | int64]
    temperature: NDArray[float64 | int64]
    time: NDArray[float64]
    engine_status: NDArray[int64] | None = None