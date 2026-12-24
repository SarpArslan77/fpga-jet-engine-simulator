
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
    # ------- Paths. -------
    firmware_src_file_paths: list[Path]
    build_firmware_dir_path: Path
    include_dir_paths: list[Path]
    linker_file_path: Path
    firmware_output_file_name: str

    # ------- Memory. -------
    mem_init_hex_file_name: str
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

    def _resolve_binary_extractor_path_str(
            self,
            riscv_toolchain_compiler_path_str: str
    ) -> str:
        # Finds '-' starting from the end.
        idx: int = riscv_toolchain_compiler_path_str.rfind("-")

        # Slices from the beginning up to and including '-'.
        base_path_str: str = riscv_toolchain_compiler_path_str[:(idx + 1)]

        # Grabs the suffix.
        suffix: str = Path(riscv_toolchain_compiler_path_str).suffix

        # Creates the binary extractor path.
        binary_extractor_path_str: str = base_path_str + "objcopy" + suffix

        return binary_extractor_path_str

    def _validate_paths(self) -> None:
        # Verifies each passed firmware source file.
        firmware_src_file_paths: list[Path] = self._cfg.firmware_src_file_paths
        if not firmware_src_file_paths:
            raise ValueError(
                "Firmware source file paths does not exist."
            )

        for firmware_src_file_path in firmware_src_file_paths:
            if not firmware_src_file_path.is_file():
                raise FileNotFoundError(
                    f"Firmware source file not found at path: {firmware_src_file_path}."
                )

        # Makes sure the 'build/firmware' directory exists.
        self._cfg.build_firmware_dir_path.mkdir(
            parents = True,
            exist_ok = True
        )

        # Verifies each passed included directory.
        for include_dir_path in self._cfg.include_dir_paths:
            if not include_dir_path.is_dir():
                raise NotADirectoryError(
                    f"Included directory not found at path: {include_dir_path}."
                )

        # Verifies the linker file.
        linker_file_path: Path = self._cfg.linker_file_path
        if not linker_file_path.is_file():
            raise FileNotFoundError(
                f"Linker file not found at path: {linker_file_path}."
            )

        return

    def __run_tool(
            self,
            cmd: list[str],
            tool_name: str
    ) -> None:
        result: CompletedProcess[str] = subprocess.run(
            args = cmd,
            cwd = self._cfg.build_firmware_dir_path,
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

    def _assemble_srcs(
            self,
            compiler_path_str: str
    ) -> list[str]:
        # Assembles (text -> object).
        c_assemble_include_flags: list[str] = [
            f"-I{dir_path}"
            for include_dir_path in self._cfg.include_dir_paths
            for dir_path in [
                include_dir_path,
                *sorted(dir for dir in include_dir_path.rglob("*") if dir.is_dir())
            ]
        ]
        obj_file_paths_str: list[str] = [
            str(self._cfg.build_firmware_dir_path / f"{firmware_src_file_path.stem}.o") for firmware_src_file_path in self._cfg.firmware_src_file_paths
        ]

        for i in range(len(self._cfg.firmware_src_file_paths)):
            obj_file_path_str: str = obj_file_paths_str[i]

            firmware_src_file_path: Path = self._cfg.firmware_src_file_paths[i]
            firmware_src_file_suffix: str = firmware_src_file_path.suffix
            if firmware_src_file_suffix in (".s", ".S"):
                asm_assemble_cmd: list[str] = [
                    compiler_path_str,
                    "-c",
                    "-march=rv32im",
                    "-mabi=ilp32",
                    str(firmware_src_file_path),
                    "-o",
                    obj_file_path_str
                ]
                self.__run_tool(
                    cmd = asm_assemble_cmd,
                    tool_name = "'Asm' Assembly"
                )
            elif firmware_src_file_suffix == ".c":
                c_assemble_cmd: list[str] = [
                    compiler_path_str,
                    "-c",
                    "-march=rv32im",
                    "-mabi=ilp32",
                    "-O2",
                    "-ffreestanding",
                    "-nostdlib",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    *c_assemble_include_flags,
                    str(firmware_src_file_path),
                    "-o",
                    obj_file_path_str
                ]
                self.__run_tool(
                    cmd = c_assemble_cmd,
                    tool_name = "'C' Assembly"
                )
            else:
                raise ValueError(
                    f"Source file is not the according type ('.s', '.S' or '.c'), got type: {firmware_src_file_suffix}"
                )

        return obj_file_paths_str

    def _link_objs(
            self,
            obj_file_paths_str: list[str],
            compiler_path_str: str
    ) -> str:
        # Links (object -> executable).
        elf_file_stem: str = Path(self._cfg.firmware_output_file_name).stem
        elf_file_path_str = str(self._cfg.build_firmware_dir_path / f"{elf_file_stem}.elf")
        link_cmd: list[str] = [
            compiler_path_str,
            "-march=rv32im",
            "-mabi=ilp32",
            "-nostdlib",
            "-T",
            str(self._cfg.linker_file_path),
            *obj_file_paths_str,
            "-o",
            elf_file_path_str,
        ]
        self.__run_tool(
            cmd = link_cmd,
            tool_name = "Linking"
        )

        return elf_file_path_str

    def _extract_binary(
            self,
            elf_file_path_str: str,
            binary_extractor_path_str: str
    ) -> Path:
        # Extracts raw machine code (executable -> binary).
        bin_file_stem: str = Path(self._cfg.firmware_output_file_name).stem
        bin_file_path_str = str(self._cfg.build_firmware_dir_path / f"{bin_file_stem}.bin")
        extract_binary_cmd: list[str] = [
            binary_extractor_path_str,
            "-O",
            "binary",
            elf_file_path_str,
            bin_file_path_str
        ]
        self.__run_tool(
            cmd = extract_binary_cmd,
            tool_name = "Binary extraction"
        )

        return Path(bin_file_path_str)

    def _format_memory(
            self,
            bin_file_path: Path
    ) -> Path:
        # Sets up the memory file path.
        mem_file_stem = Path(self._cfg.mem_init_hex_file_name).stem
        mem_file_path: Path = self._cfg.build_firmware_dir_path / f"{mem_file_stem}.mem"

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
        compiler_path: Path = self._executable_locater.locate_riscv_toolchain()
        compiler_path_str = str(compiler_path)

        # Derives the paths to binary extractor.
        binary_extractor_path_str = self._resolve_binary_extractor_path_str(riscv_toolchain_compiler_path_str = compiler_path_str)

        # Validates the passed paths.
        self._validate_paths()

        # Assembles, links and binary extracts the source files.
        obj_file_paths_str: list[str] = self._assemble_srcs(compiler_path_str = compiler_path_str)
        elf_file_path_str: str = self._link_objs(
            obj_file_paths_str = obj_file_paths_str,
            compiler_path_str = compiler_path_str
        )
        bin_file_path: Path = self._extract_binary(
            elf_file_path_str = elf_file_path_str,
            binary_extractor_path_str = binary_extractor_path_str
        )

        # Formats for hardware memory (binary -> '.mem').
        mem_file_path: Path = self._format_memory(bin_file_path = bin_file_path)

        return mem_file_path