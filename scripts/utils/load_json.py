
#* scripts/utils/load_json.py

#* ======= Libraries =======
# ------- Natives. -------
import json

from pathlib import Path
from typing import Any

#* ======= JSON Loader =======
def load_json(cfg_json_file_name: str) -> dict[str, Any]:
    #? When Cocotb executes the tests through the runner, it switches the
    #   current working directory to the simulators output folder 'sim_build'.
    #   --> Absolute path has to be passed and not just json file name.
    # Imports the JSON file.
    MAIN_DIR_PATH: Path = Path(__file__).resolve().parent
    CFG_JSON_FILE_STEM: str = Path(cfg_json_file_name).stem
    CFG_JSON_FILE_PATH: Path = MAIN_DIR_PATH / f"{CFG_JSON_FILE_STEM}.json"

    try:
        with open(
            file = CFG_JSON_FILE_PATH,
            mode = "r",
            encoding = "utf-8"
        ) as f:
            config: dict[str, dict[str, Any]] = json.load(f)
    except FileNotFoundError as err:
        raise FileNotFoundError(
            f"Configuration file not found at '{CFG_JSON_FILE_PATH}'."
        ) from err
    except json.JSONDecodeError as err:
        #? err.lineno: Row number of the encountered error.
        #? err.colno: Column number of the encountered error.
        #? err.msg: Message of the encountered error.
        raise ValueError(
            f"Corrupt or malformed JSON syntax encountered in '{CFG_JSON_FILE_PATH}' "
            f"at line {err.lineno}, column {err.colno}: {err.msg}"
        ) from err

    return config
