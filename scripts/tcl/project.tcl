#* scripts/tcl/project.tcl

#* 1. Clean Workspace & Define Project Directory
set SCRIPTS_DIR [file dirname [file normalize [info script]]]
set MAIN_DIR [file normalize "$SCRIPTS_DIR/../.."]
set BUILD_DIR  "$MAIN_DIR/build"
set OUTPUT_DIR "$BUILD_DIR/project"
set PART "xc7a35tcpg236-1"
set PROJECT_NAME "fpga-jet-engine-simulator"
set RTL_DIR "$MAIN_DIR/rtl"
set ENGINE_DIR "$RTL_DIR/engine"
set SOC_DIR "$RTL_DIR/soc"
set SOC_TOP "soc_top"

file mkdir $OUTPUT_DIR

#? create_project: Initializes a new project.
#? -force: Tells Vivado to overwrite the project if a folder with that name already exists.
#* 2. Create the Vivado Project
create_project -force $PROJECT_NAME $OUTPUT_DIR -part $PART

#? add_files: Tells Vivado to ingest design source files (Verilog, SystemVerilog, VHDL or header files).
#* 3. Add all RTL and Header Sources recursively
add_files $RTL_DIR

#? set_property <prop_name> <value> <target>: Changes project or file attributes.
#? current_fileset: Returns the active design file set (f.e. sources_1).
#? update_compile_order: Instructs Vivado to re-parse the source files and construct the hardware hierarchy tree.
#* 4. Configure Search Directories & Top Module
set_property include_dirs [list $ENGINE_DIR $SOC_DIR] [current_fileset]
set_property top $SOC_TOP [current_fileset]
update_compile_order -fileset sources_1

#? create_bd_design <block_design_canvas_name>: Creates a block design canvas.
#* 5. Auto-Generate IP Integrator Block Design.
# [soc_bd.bd].
create_bd_design "soc_bd"

#? create_bd_cell -type module -reference <rtl_module_name> <instance_name>: Takes raw RTL source modules and instantiates them directly as blocks.
# Instantiates the RTL modules as Block Design cells.
create_bd_cell -type module -reference picorv32_axi picorv32_0
create_bd_cell -type module -reference axi4_lite_interconnect interconnect_0
create_bd_cell -type module -reference mem mem_0
create_bd_cell -type module -reference aircraft_engine_simulator_top engine_0

#? create_bd_port -dir I/O [-type] <wire_name>: Creates external pins.
#? - I: Input & O: Output.
#? - type clk / rst: Tells Vivado what semantic signal type it is (clock or reset).
# Creates top-level external ports.
create_bd_port -dir I -type clk s_axi_aclk
create_bd_port -dir I -type rst s_axi_aresetn
create_bd_port -dir O trap
create_bd_port -dir O is_engine_broken

#? connect_bd_net [pin_a] [pin_b]: Wİres two pins or ports together.
#? [get_bd_pins ...]: Query command that finds and returns handles to specific pins inside the block design based on path matching.
# Connects the clock and reset.
connect_bd_net [get_bd_ports s_axi_aclk] \
    [get_bd_pins picorv32_0/clk] \
    [get_bd_pins interconnect_0/s_axi_aclk] \
    [get_bd_pins mem_0/s_axi_aclk] \
    [get_bd_pins engine_0/s_axi_aclk]

connect_bd_net [get_bd_ports s_axi_aresetn] \
    [get_bd_pins picorv32_0/resetn] \
    [get_bd_pins interconnect_0/s_axi_aresetn] \
    [get_bd_pins mem_0/s_axi_aresetn] \
    [get_bd_pins engine_0/s_axi_aresetn]

# Connects top-level status pins.
connect_bd_net [get_bd_pins picorv32_0/trap] [get_bd_ports trap]
connect_bd_net [get_bd_pins engine_0/is_engine_broken] [get_bd_ports is_engine_broken]

#? foreach sig {list...}: Loops through each string in list, substituting '$sig' dynamically
# Connects common broadcast buses (interconnect <-> memory & engine).
foreach sig {awaddr awprot wdata wstrb araddr arprot} {
    connect_bd_net [get_bd_pins interconnect_0/m_axi_$sig] \
        [get_bd_pins mem_0/s_axi_$sig] \
        [get_bd_pins engine_0/s_axi_$sig]
}

# Connects slave 0 (interconnect <-> memory).
foreach sig {awvalid awready wvalid wready bresp bvalid bready arvalid arready rvalid rdata rresp rready} {
    connect_bd_net [get_bd_pins interconnect_0/m0_axi_$sig] [get_bd_pins mem_0/s_axi_$sig]
}

# Connects slave 1 (interconnect <-> engine).
foreach sig {awvalid awready wvalid wready bresp bvalid bready arvalid arready rvalid rdata rresp rready} {
    connect_bd_net [get_bd_pins interconnect_0/m1_axi_$sig] [get_bd_pins engine_0/s_axi_$sig]
}

# Connects CPU <-> interconnect.
foreach sig {awaddr awprot awvalid awready wdata wstrb wvalid wready bvalid bready araddr arprot arvalid arready rvalid rdata rready} {
    connect_bd_net [get_bd_pins picorv32_0/mem_axi_$sig] [get_bd_pins interconnect_0/s_axi_$sig]
}

#? regenerate_bd_layout: Automatically runs Vivado's auto-layout algorithm, so the blocks look neat and orgamized.
#? save_bd_design: Saves the block diagram file to disk.
#? close_bd_design: Closes the canvas workspace.
# Auto-arranges boxes and saves the design. (Fixed typo: regerante -> regenerate)
regenerate_bd_layout
save_bd_design
close_bd_design [get_bd_designs soc_bd]

# Ensure soc_top remains the primary top-level module
set_property top "soc_top" [current_fileset]
update_compile_order -fileset sources_1

#* 6. GUI Handling
#? $argv: List, containiny any command-line arguments.
#? lsearch -exact $argv <seach_term>: Searches the arguments list for the exact string. IF found, returns the index position; if not, returns '-1'.
#? if {condition} {...}: Conditional block.
# Opens GUI per default, exits if 'NO_GUI' is passed.
set NO_GUI 0
if {[lsearch -exact $argv "NO_GUI"] != -1} {
    set NO_GUI 1
}

#? start_gui: Launches the Vivado Graphical User Interface.
#? show_schematic [get_cells]: Automatically pops up Vivado's interactive schematic viewer.
if {$NO_GUI} {
    puts "======================================================================"
    puts " Project created successfully (Headless Mode):"
    puts " $OUTPUT_DIR/$PROJECT_NAME.xpr"
    puts "======================================================================"
    exit
} else {
    puts "======================================================================"
    puts " Project created successfully. Launching Vivado GUI & RTL Schematic..."
    puts "======================================================================"
    start_gui
    synth_design -rtl -name rtl_1
    show_schematic [get_cells]
}