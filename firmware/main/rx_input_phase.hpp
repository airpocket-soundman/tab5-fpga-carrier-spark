#pragma once
namespace dock_rx_phase {
// Official SDK edge selection, not the historical input-only override.
struct State {bool positive=false,configured_verified=false,reset_verified=false,receive_verified=false,completed_verified=false;int before_i=-1,before_o=-1,reset_i=-1,reset_o=-1,receive_i=-1,receive_o=-1,completed_i=-1,completed_o=-1;};
constexpr unsigned source_output_parity(unsigned i,unsigned o,unsigned matrix){return i^o^matrix;}
constexpr unsigned core_output_relative_parity(unsigned i,unsigned o,unsigned matrix){return i^source_output_parity(i,o,matrix);}
}
