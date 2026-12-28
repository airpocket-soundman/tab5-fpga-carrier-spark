create_clock -name osc27 -period 37.037037 [get_ports {sys_clk}]
create_generated_clock -name core54 -source [get_ports {sys_clk}] -multiply_by 2 [get_nets {core_clk}]
create_generated_clock -name sampler216 -source [get_ports {sys_clk}] -multiply_by 8 [get_nets {filter_clk}]
// Aperiodic conditioned clock has >=5sample spacing and2sample HIGH.
// Independent conservative54MHz/50percent clock bounds both minimum pulse widths.
// Do not invent a fixed divide ratio/phase for this conditional clock.
create_clock -name conditioned_reply54 -period 18.518519 [get_nets {core/clean_reply_clk}]
// Initial unwaived run: no false paths, multicycle or asynchronous groups.
report_timing -setup -max_paths 50
report_timing -hold -max_paths 50
report_timing -recovery -max_paths 50
report_timing -removal -max_paths 50
report_timing -setup -from [get_regs {core/clock_conditioner/*}] -to [get_regs {core/clock_conditioner/*}] -max_paths 100
report_timing -hold -from [get_regs {core/clock_conditioner/*}] -to [get_regs {core/clock_conditioner/*}] -max_paths 100

# Bundled-data first stage only: the reviewed 30 endpoint pairs plus strip and token flags (bits 50, 51).
# All-scenes integration: verify remaining STA and simulation independently.
# EXACT_EXCEPTION_COUNT 32; do not wildcard or exempt metadata_bus.
set_false_path -from [get_pins {core/fast_metadata_10_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_10_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_16_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_16_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_17_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_17_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_18_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_18_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_19_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_19_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_20_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_20_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_21_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_21_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_22_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_22_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_23_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_23_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_25_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_25_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_32_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_32_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_33_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_33_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_34_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_34_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_35_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_35_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_36_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_36_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_37_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_37_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_38_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_38_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_39_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_39_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_40_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_40_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_41_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_41_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_42_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_42_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_43_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_43_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_44_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_44_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_45_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_45_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_46_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_46_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_47_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_47_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_48_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_48_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_49_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_49_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_8_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_8_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_9_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_9_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_50_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_50_s0/D}]
set_false_path -from [get_pins {core/fast_metadata_51_s0/Q}] -to [get_pins {core/fast_serializer.serializer/metadata_meta_51_s0/D}]

# Pad registers (filter_clk). A reply byte is launched by one conditioned clock and taken at the
# sampler edge that raises the next one, at least five sampler periods (23.148 ns) later.
set_max_delay -from [get_clocks {conditioned_reply54}] -to [get_regs {core/pad_out.pad_byte*}] 19.0
# Renderer/link state is constant from several SYS clocks before the offer until the reply ends.
set_max_delay -from [get_clocks {core54}] -to [get_regs {core/pad_out.pad_byte*}] 30.0
set_max_delay -from [get_regs {core/pad_out.open_byte*}] -to [get_regs {core/pad_out.pad_byte*}] 9.0
set_max_delay -from [get_regs {core/fast_serializer.late_offer*}] -to [get_regs {core/pad_out.pad_byte*}] 12.0
set_max_delay -from [get_regs {core/pad_out.pad_byte*}] -to [get_ports {data[0] data[1] data[2] data[3] data[4] data[5] data[6] data[7]}] 6.5
report_timing -setup -from [get_clocks {conditioned_reply54}] -to [get_regs {core/pad_out.pad_byte*}] -max_paths 60
report_timing -setup -from [get_regs {core/fast_serializer.late_offer* core/pad_out.open_byte*}] -to [get_regs {core/pad_out.pad_byte*}] -max_paths 60
report_timing -setup -to [get_regs {core/pad_out.pad_byte*}] -max_paths 60
report_timing -hold -to [get_regs {core/pad_out.pad_byte*}] -max_paths 60
report_timing -setup -from [get_clocks {sampler216}] -to [get_regs {core/pad_out.pad_byte*}] -max_paths 60
report_timing -setup -from [get_regs {core/pad_out.pad_byte*}] -to [get_ports {data[0] data[1] data[2] data[3] data[4] data[5] data[6] data[7]}] -max_paths 40

# Reply FIFO. Gray pointers change one bit per clock; a byte is in the LUT RAM at least one SYS clock
# before the pointer that shows it and does not change until it has been read.
# The top Gray bit equals the top bit of the pointer, and synthesis keeps only published[7] for both.
set_max_delay -from [get_regs {core/fast_serializer.feed/write_gray* core/fast_serializer.feed/published_7*}] -to [get_regs {core/fast_serializer.serializer/write_meta*}] 8.0
set_max_delay -from [get_regs {core/fast_serializer.serializer/fifo_read_gray*}] -to [get_regs {core/fast_serializer.feed/gray_meta*}] 12.0
set_false_path -hold -from [get_regs {core/fast_serializer.feed/write_gray* core/fast_serializer.feed/published_7*}] -to [get_regs {core/fast_serializer.serializer/write_meta*}]
set_false_path -hold -from [get_regs {core/fast_serializer.serializer/fifo_read_gray*}] -to [get_regs {core/fast_serializer.feed/gray_meta*}]
set_false_path -from [get_clocks {core54}] -to [get_regs {core/fast_serializer.serializer/fifo_byte*}]
report_timing -setup -from [get_regs {core/fast_serializer.feed/write_gray* core/fast_serializer.feed/published_7*}] -to [get_regs {core/fast_serializer.serializer/write_meta*}] -max_paths 20
report_timing -setup -from [get_regs {core/fast_serializer.feed/*}] -to [get_regs {core/fast_serializer.feed/*}] -max_paths 40
