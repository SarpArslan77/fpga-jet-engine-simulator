
#* scripts/python/build_firmware.py

#* ======= Libraries =======
# ------- Natives. -------
from dataclasses import dataclass
from pathlib import Path
import subprocess

from subprocess import CompletedProcess

# ------- Custom. -------
from scripts.toolchains.locate_executables import ExecutableLocater

#* ======= Config Firmware Builder Dataclass =======
@dataclass(frozen = True, slots = True)
class CfgFirmwareBuilder:
    assembly_file_path: Path
    build_firmware_dir_Path: Path
    instruction_memory_base_addr_str: str
    mem_file_name: str
    mem_size_bytes: int

#* ======= Firmware Builder Class =======
class FirmwareBuilder:
    def __init__(
            self,
            cfg_firmware_builder: CfgFirmwareBuilder,
            executable_locater: ExecutableLocater
    ) -> None:
        self._cfg: CfgFirmwareBuilder = cfg_firmware_builder
        self._executable_locater: ExecutableLocater = executable_locater

    def _resolve_toolchain(
            self,
            riscv_toolchain_compiler_path_str: str
    ) -> tuple[str, str, str]:
        # Finds '-' starting from the end.
        idx: int = riscv_toolchain_compiler_path_str.rfind("-")

        # Slices from the beginning up to and including '-'.
        base_path: str = riscv_toolchain_compiler_path_str[:(idx + 1)]

        # Grabs the suffix.
        suffix: str = Path(riscv_toolchain_compiler_path_str).suffix

        # Creates the tool paths.
        assembler_path_str: str = base_path + "as" + suffix
        linker_path_str: str = base_path + "ld" + suffix
        binary_extractor_path_str: str = base_path + "objcopy" + suffix

        return (
            assembler_path_str,
            linker_path_str,
            binary_extractor_path_str
        )

    def _run_tool(
            self,
            cmd: list[str],
            tool_name: str
    ) -> None:
        result: CompletedProcess[str] = subprocess.run(
            args = cmd,
            cwd = self._cfg.build_firmware_dir_Path,
            capture_output = True,
            check = False,
            text = True
        )
        result_returncode: int = result.returncode
        if result_returncode != 0:
            print()
            print(f"[{tool_name.upper()} FAILED]")
            print(result.stdout)
            print(result.stderr)
            raise RuntimeError(
                f"{tool_name} failed with exit code {result_returncode}. See output above."
            )

    def _format_memory(
            self,
            bin_file_path: Path
    ) -> Path:
        # Sets up the memory file path.
        mem_file_stem = Path(self._cfg.mem_file_name).stem
        mem_file_path: Path = self._cfg.build_firmware_dir_Path / f"{mem_file_stem}.mem"

        # Checks whether bytes are 4-word addressable.
        raw_bytes: bytes = bin_file_path.read_bytes()
        bytes_len: int = len(raw_bytes)
        if bytes_len % 4 != 0:
            raise ValueError(
                f"Binary size ({bytes_len} bytes) is not 32-bit word aligned."
            )

        # Converts the raw binaries to hexadecimal words.
        hex_words: list[str] = []
        for i in range(0, bytes_len, 4):
            hex_word: int = int.from_bytes(
                raw_bytes[i: (i + 4)],
                byteorder = "little",
                signed = False
            )
            hex_words.append(f"{hex_word:08x}")

        # Zero-pads remaining memory words to match hardware RAM depth and catch overflows.
        hex_words_len: int = len(hex_words)
        total_words: int = self._cfg.mem_size_bytes // 4
        if hex_words_len > total_words:
            raise ValueError(
                f"Firmware ({hex_words_len} words) exceeds allocated RAM ({total_words}) words."
            )

        hex_words.extend(["00000000"] * (total_words - hex_words_len))

        # Writes the hexadecimal words into '.mem' file.
        mem_file_path.write_text(
            data = "\n".join(hex_words) + "\n",
            encoding = "utf-8"
        )

        return mem_file_path

    def build_firmware(self) -> Path:
        # Locates the RISC-V toolchain compiler.
        riscv_toolchain_compiler_path: Path = self._executable_locater.locate_riscv_toolchain()

        # Derives the paths to tools assembler, linker and binary extractor.
        (   assembler_path_str,
            linker_path_str,
            binary_extractor_path_str
        ) = self._resolve_toolchain(riscv_toolchain_compiler_path_str = str(riscv_toolchain_compiler_path))

        # Prepares the workspace.
        if not self._cfg.assembly_file_path.is_file():
            raise FileNotFoundError(
                f"Assembly file not found at path: {self._cfg.assembly_file_path}"
            )

        self._cfg.build_firmware_dir_Path.mkdir(
            parents = True,
            exist_ok = True
        )

        # Assembles (text -> object).
        assembly_file_path_str = str(self._cfg.assembly_file_path)

        assembly_file_stem: str = self._cfg.assembly_file_path.stem
        obj_file_path_str = str(self._cfg.build_firmware_dir_Path / f"{assembly_file_stem}.o")

        assemble_cmd: list[str] = [
            assembler_path_str,
            "-march=rv32i",
            "-mabi=ilp32",
            assembly_file_path_str,
            "-o",
            obj_file_path_str
        ]
        self._run_tool(
            cmd = assemble_cmd,
            tool_name = "Assembly"
        )

        # Links (object -> executable).
        elf_file_path_str = str(self._cfg.build_firmware_dir_Path / f"{assembly_file_stem}.elf")
        link_cmd: list[str] = [
            linker_path_str,
            "-m",
            "elf32lriscv",
            "-Ttext",
            self._cfg.instruction_memory_base_addr_str,
            obj_file_path_str,
            "-o",
            elf_file_path_str
        ]
        self._run_tool(
            cmd = link_cmd,
            tool_name = "Linking"
        )

        # Extracts raw machine code (executable -> binary).
        bin_file_path_str = str(self._cfg.build_firmware_dir_Path / f"{assembly_file_stem}.bin")
        binary_extract_cmd: list[str] = [
            binary_extractor_path_str,
            "-O",
            "binary",
            elf_file_path_str,
            bin_file_path_str
        ]
        self._run_tool(
            cmd = binary_extract_cmd,
            tool_name = "Binary extraction"
        )

        # Formats for hardware memory (binary -> '.mem').
        mem_file_path: Path = self._format_memory(bin_file_path = Path(bin_file_path_str))

        return mem_file_path