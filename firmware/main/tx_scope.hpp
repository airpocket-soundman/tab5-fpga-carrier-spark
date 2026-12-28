#pragma once
namespace tx_policy {
constexpr bool dma(bool selected,bool capability,bool warming,bool batch_only,bool extended,bool explicit_probe) {
    return selected && !capability && !warming && (!batch_only || extended || explicit_probe);
}
}
