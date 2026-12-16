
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

#* 2. Create the Vivado Project
create_project -force $PROJECT_NAME $OUTPUT_DIR -part $PART

#* 3. Add all RTL and Header Sources recursively
add_files $RTL_DIR

#* 4. Configure Search Directories & Top Module
set_property include_dirs [list $ENGINE_DIR $SOC_DIR] [current_fileset]
set_property top $SOC_TOP [current_fileset]
update_compile_order -fileset sources_1

#* 5. GUI Handling
# Opens GUI per default, exists if 'NO_GUI' is passed.
set NO_GUI 0
if {[lsearch -exact $argv "NO_GUI"] != -1} {
    set NO_GUI 1
}

if {$NO_GUI} {
    puts "======================================================================"
    puts " Project created successfully (Headless Mode):"
    puts " $OUTPUT_DIR/$PROJECT_NAME.xpr"
    puts "======================================================================"
    exit
} else {
    puts "======================================================================"
    puts " Project created successfully. Launching Vivado GUI..."
    puts "======================================================================"
    start_gui
}