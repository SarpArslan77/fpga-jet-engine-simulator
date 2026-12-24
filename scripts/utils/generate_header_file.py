
#* scripts/python/generate_header_file.py

#* ======= Library =======
# ------- Native. -------
#? Mapping: Read-only dictionary type hint.
from collections.abc import Mapping
from typing import Literal

# ------- External. -------
from pathlib import Path

#* ======= Header File Generation =======
def generate_header_file(
        file_name: str,
        language: Literal["verilog", "c"],
        params: Mapping[str, int | str],
        header_file_dir_path: Path
) -> None:
    """
    Generates a C or Verilog preprocessor header file from a parameter mapping.

    Builds standardized include guards derived from the target filename, wraps
    string values in double quotes, formats numeric constants as raw literals,
    and writes the resulting macro definitions to disk.

    Args:
        file_name (str): Output header filename including extension (e.g., 'firmware_params.h').
        language (Literal["verilog", "c"]): Target HDL or C dialect controlling preprocessor
            directive prefixes ('`' for Verilog, '#' for C).
        params (Mapping[str, int | str]): Dictionary of macro names and their integer or
            string values.
        header_file_dir_path (Path): Destination directory where the header file is written.

    Raises:
        ValueError: If an unsupported language dialect is provided.
        RuntimeError: If creating the target directory or writing the header file fails.

    Returns:
        None
    """
    # Converts the filename into a standard uppercase guard without dots.
    guard_file_name: str = file_name.replace(".", "_").upper()

    preprocessor_prefix: str
    if (language == "verilog"):
        preprocessor_prefix = "`"
    elif (language == "c"):
        preprocessor_prefix = "#"
    else:
        raise ValueError(
            f"Passed input 'language' has to be 'verilog' or 'c', got {language}"
        )

    #? ifndef ... `ndif: If Not Defined:
    #   -> NO: Continues compiling.
    #   -> YES: Skips everything between this line and the matching '`endif'.
    #? define ENGINE_TOP_MODULE_PARAMS_VH (f.e.): Marks this as defined, works as a latch.
    lines: list[str] = [
        f"{preprocessor_prefix}ifndef {guard_file_name}",
        f"{preprocessor_prefix}define {guard_file_name}",
        "",
        "// Auto-generated header file",
        ""
    ]

    for parameter, value in params.items():
        # Wraps str values in double quotes when writing.
        formatted_value: str = f'"{value}"' if isinstance(value, str) else str(value)

        # Defines verilog macros.
        lines.append(f"{preprocessor_prefix}define {parameter} {formatted_value}")

    lines.extend(
        [
            "",
            f"{preprocessor_prefix}endif // {guard_file_name}\n"
        ]
    )

    # Saves the file.
    target_header_file_path: Path = header_file_dir_path / file_name

    try:
        # Ensures target directory exists.
        target_header_file_path.parent.mkdir(
            parents = True,
            exist_ok = True
        )

        with open(
            file = target_header_file_path,
            mode = "w",
            encoding = "utf-8"
        ) as f:
            f.write("\n".join(lines))
    except OSError as err:
        # Halts pipeline before Vivado or Icarus Verilog is invoked on a missing header.
        raise RuntimeError(
            f"Failed to write header file to '{target_header_file_path}': {err}"
        ) from err