source $::env(SCRIPTS_DIR)/openroad/common/io.tcl
source $::env(SCRIPTS_DIR)/openroad/common/set_global_connections.tcl
set_global_connections

set secondary []
foreach vdd $::env(VDD_NETS) gnd $::env(GND_NETS) {
    if { $vdd != $::env(VDD_NET)} {
        lappend secondary $vdd
        set db_net [[ord::get_db_block] findNet $vdd]
        if {$db_net == "NULL"} {
            set net [odb::dbNet_create [ord::get_db_block] $vdd]
            $net setSpecial
            $net setSigType "POWER"
        }
    }
    if { $gnd != $::env(GND_NET)} {
        lappend secondary $gnd
        set db_net [[ord::get_db_block] findNet $gnd]
        if {$db_net == "NULL"} {
            set net [odb::dbNet_create [ord::get_db_block] $gnd]
            $net setSpecial
            $net setSigType "GROUND"
        }
    }
}

set_voltage_domain -name CORE -power $::env(VDD_NET) -ground $::env(GND_NET) \
    -secondary_power $secondary

# ---------------------------------------------------------------- lưới core
set arg_list [list]
if { $::env(PDN_ENABLE_PINS) } {
    lappend arg_list -pins "$::env(PDN_VERTICAL_LAYER) $::env(PDN_HORIZONTAL_LAYER)"
}
define_pdn_grid \
    -name stdcell_grid \
    -starts_with POWER \
    -voltage_domain CORE \
    {*}$arg_list

set arg_list [list]
append_if_equals arg_list PDN_EXTEND_TO "core_ring" -extend_to_core_ring
append_if_equals arg_list PDN_EXTEND_TO "boundary" -extend_to_boundary

add_pdn_stripe \
    -grid stdcell_grid \
    -layer $::env(PDN_VERTICAL_LAYER) \
    -width $::env(PDN_VWIDTH) \
    -pitch $::env(PDN_VPITCH) \
    -offset $::env(PDN_VOFFSET) \
    -spacing $::env(PDN_VSPACING) \
    -starts_with POWER \
    {*}$arg_list

add_pdn_stripe \
    -grid stdcell_grid \
    -layer $::env(PDN_HORIZONTAL_LAYER) \
    -width $::env(PDN_HWIDTH) \
    -pitch $::env(PDN_HPITCH) \
    -offset $::env(PDN_HOFFSET) \
    -spacing $::env(PDN_HSPACING) \
    -starts_with POWER \
    {*}$arg_list

add_pdn_connect \
    -grid stdcell_grid \
    -layers "$::env(PDN_VERTICAL_LAYER) $::env(PDN_HORIZONTAL_LAYER)"

if { $::env(PDN_ENABLE_RAILS) == 1 } {
    add_pdn_stripe \
        -grid stdcell_grid \
        -layer $::env(PDN_RAIL_LAYER) \
        -width $::env(PDN_RAIL_WIDTH) \
        -followpins
    add_pdn_connect \
        -grid stdcell_grid \
        -layers "$::env(PDN_RAIL_LAYER) $::env(PDN_VERTICAL_LAYER)"
}

# ---------------------------------------------------------------- lưới SRAM
set sram_inst_name u_sram
set sram_inst [[ord::get_db_block] findInst $sram_inst_name]
if { $sram_inst == "NULL" } {
    error "pdn_cpu_sram.tcl: không tìm thấy instance $sram_inst_name"
}
set sram_orient [$sram_inst getOrient]
puts "\[pdn_cpu_sram\] $sram_inst_name hướng $sram_orient"

define_pdn_grid \
    -macro \
    -instances $sram_inst_name \
    -name sram_grid \
    -starts_with POWER \
    -halo "$::env(PDN_HORIZONTAL_HALO) $::env(PDN_VERTICAL_HALO)"

if { [lsearch -exact {R90 R270 MXR90 MYR90} $sram_orient] >= 0 } {
    puts "\[pdn_cpu_sram\] rail met2 dọc -> strap met3 ngang trên macro"
    add_pdn_stripe \
        -grid sram_grid \
        -layer met3 \
        -width 1.6 \
        -pitch 40 \
        -offset 10 \
        -spacing 1.7 \
        -starts_with POWER
    add_pdn_connect -grid sram_grid -layers "met2 met3"
    add_pdn_connect -grid sram_grid -layers "met3 $::env(PDN_VERTICAL_LAYER)"
} else {
    puts "\[pdn_cpu_sram\] rail met2 ngang -> nối thẳng strap $::env(PDN_VERTICAL_LAYER) của core xuống met2"
    add_pdn_connect -grid sram_grid -layers "met2 $::env(PDN_VERTICAL_LAYER)"
}

# ------------------------------------------------------------- lưới cpu_core

set cpu_core_inst_name u_cpu_core
set cpu_core_inst [[ord::get_db_block] findInst $cpu_core_inst_name]
if { $cpu_core_inst != "NULL" } {
    puts "\[pdn_cpu_sram\] tìm thấy $cpu_core_inst_name -> tạo lưới riêng"
    define_pdn_grid \
        -macro \
        -instances $cpu_core_inst_name \
        -name cpu_core_grid \
        -starts_with POWER \
        -halo "$::env(PDN_HORIZONTAL_HALO) $::env(PDN_VERTICAL_HALO)"

    add_pdn_connect -grid cpu_core_grid -layers "$::env(PDN_VERTICAL_LAYER) $::env(PDN_HORIZONTAL_LAYER)"
} else {
    puts "\[pdn_cpu_sram\] không có instance $cpu_core_inst_name trong design này -> bỏ qua (bình thường với config chỉ-SRAM)"
}
