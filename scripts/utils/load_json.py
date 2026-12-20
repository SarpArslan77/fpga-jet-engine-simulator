
#* scripts/utils/load_json.py

#* ======= Libraries =======
# ------- Natives. -------
import json

from pathlib import Path
from typing import Any

#* ======= JSON Loader =======
def load_json(json_file_path: Path) -> dict[str, Any]:
    #? When Cocotb executes the tests through the runner, it switches the
    #   current working directory to the simulators output folder 'sim_build'.
    #   --> Absolute path has to be passed and not just json file name.
    # Imports the JSON file.
    try:
        with open(
            file = json_file_path,
            mode = "r",
            encoding = "utf-8"
        ) as f:
            data: dict[str, dict[str, Any]] = json.load(f)
    except FileNotFoundError as err:
        raise FileNotFoundError(
            f"Configuration file not found at '{json_file_path}'."
        ) from err
    except json.JSONDecodeError as err:
        #? err.lineno: Row number of the encountered error.
        #? err.colno: Column number of the encountered error.
        #? err.msg: Message of the encountered error.
        raise ValueError(
            f"Corrupt or malformed JSON syntax encountered in '{json_file_path}' "
            f"at line {err.lineno}, column {err.colno}: {err.msg}"
        ) from err

    return data
