// Freitas-Class Respirocyte Onboard Control Computer (PDK-1 Merkle Rotary)
//
// Targets steric-eda 4-phase dual-rail sequential synthesis onto diamondoid
// PDK-1 Merkle rotary 4-bar linkages (zero sliding sleeves, 310.15 K blood).
//
// Sensor Inputs:
//   o2_env[1:0]  : Ambient blood pO2 (00=hypoxic, 01=venous, 10=capillary, 11=alveolar)
//   co2_env[1:0] : Ambient blood pCO2 (00=alveolar, 01=arterial, 10=venous, 11=hypercapnic)
//   o2_full      : Internal 1,000 atm O2 tank upper pressure switch
//   o2_empty     : Internal O2 tank lower floor switch
//   co2_full     : Internal 1,000 atm CO2 tank upper pressure switch
//   co2_empty    : Internal CO2 tank lower floor switch
//   cmd[1:0]     : Physician acoustic command
//                  00=NORMAL, 01=BOOST, 10=PURGE/BALLAST, 11=SAFE_RESET
//   fault_in     : Hardware thermal (>313 K) or over-pressure (>1,050 atm) trip
//
// Registered Glitch-Free Actuators & State:
//   mode[1:0]    : 00=COAST, 01=LUNG_LOAD, 10=TISSUE_DELIVER, 11=SAFE_FAULT
//   fault_lat    : Sticky hardware failsafe latch (cleared only by cmd=11 & !fault_in)
//   o2_load      : O2 sorting rotors INWARD (pulmonary loading)
//   o2_rel       : O2 sorting rotors OUTWARD (tissue delivery)
//   co2_up       : CO2 sorting rotors INWARD (tissue scrubbing)
//   co2_vent     : CO2 sorting rotors OUTWARD (pulmonary venting)
//   gluc_en      : Glucose-O2 chemomechanical fuel-cell throttle enable
//   ballast      : Water-ballast buoyancy trim valve (apheresis purge)
//   safe_lock    : Global mechanical sorting-rotor safety interlock
module respirocyte_controller (
    input            clk,
    input      [1:0] o2_env,
    input      [1:0] co2_env,
    input            o2_full,
    input            o2_empty,
    input            co2_full,
    input            co2_empty,
    input      [1:0] cmd,
    input            fault_in,
    output reg [1:0] mode,
    output reg       fault_lat,
    output reg       o2_load,
    output reg       o2_rel,
    output reg       co2_up,
    output reg       co2_vent,
    output reg       gluc_en,
    output reg       ballast,
    output reg       safe_lock
);
    // Acoustic command decode
    wire cmd_normal = (cmd == 2'b00);
    wire cmd_boost  = (cmd == 2'b01);
    wire cmd_purge  = (cmd == 2'b10);
    wire cmd_safe   = (cmd == 2'b11);

    // Sensor paradox (simultaneous full + empty) also trips the hardware failsafe
    wire tank_paradox = (o2_full & o2_empty) | (co2_full & co2_empty);
    wire trip_now     = fault_in | tank_paradox;
    wire next_fault   = trip_now | (fault_lat & ~cmd_safe);
    wire locked       = next_fault | cmd_safe;

    // Physiological capillary zone classification
    wire lung_zone   = (o2_env == 2'b11) & ~co2_env[1];
    wire tissue_zone = ~o2_env[1] | (co2_env == 2'b11);
    wire deliver_req = (cmd_normal & ~lung_zone & tissue_zone) | cmd_boost;

    // Mutually exclusive sorting-rotor, ballast, and glucose-engine commands
    wire want_o2_load  = ~locked & cmd_normal & lung_zone & ~o2_full;
    wire want_o2_rel   = ~locked & deliver_req & ~o2_empty;
    wire want_co2_vent = ~locked & cmd_normal & lung_zone & ~co2_empty;
    wire want_co2_up   = ~locked & deliver_req & ~co2_full;
    wire want_ballast  = ~locked & cmd_purge;

    wire any_load      = want_o2_load | want_co2_vent;
    wire any_deliver   = want_o2_rel | want_co2_up;
    wire want_gluc_en  = (any_load | any_deliver) | want_ballast;

    wire next_mode0    = locked | (any_load & ~any_deliver);
    wire next_mode1    = locked | any_deliver;
    wire [1:0] next_mode = {next_mode1, next_mode0};

    always @(posedge clk) begin
        fault_lat <= next_fault;
        mode      <= next_mode;
        o2_load   <= want_o2_load;
        o2_rel    <= want_o2_rel;
        co2_up    <= want_co2_up;
        co2_vent  <= want_co2_vent;
        gluc_en   <= want_gluc_en;
        ballast   <= want_ballast;
        safe_lock <= locked;
    end
endmodule
