#include "game/world_packets.hpp"

namespace wowee {
namespace game {

void GuildBankData::apply(const GuildBankList& list) {
    money = list.money;
    if (list.tabsIncluded) {
        tabs.resize(list.tabs.size());
        for (std::size_t i = 0; i < tabs.size(); ++i) {
            tabs[i].tabName = list.tabs[i].tabName;
            tabs[i].tabIcon = list.tabs[i].tabIcon;
        }
    }
    if (list.tabId < withdrawalsLeft.size()) withdrawalsLeft[list.tabId] = list.withdrawalsLeft;
    if (list.tabId >= tabs.size()) return;

    auto& items = tabs[list.tabId].items;
    // CMaNGOS sends the names with no items and the first tab's items after
    // them, so names alone say nothing about what is in the tab.
    if (list.wholeTab && !(list.tabsIncluded && list.items.empty())) items.clear();
    for (const GuildBankItemSlot& slot : list.items) {
        std::erase_if(items, [&](const GuildBankItemSlot& s) { return s.slotId == slot.slotId; });
        if (slot.itemEntry != 0) items.push_back(slot);
    }
}

const GuildBankItemSlot* GuildBankData::itemAt(int tab, int slot) const {
    if (tab < 0 || tab >= static_cast<int>(tabs.size())) return nullptr;
    for (const GuildBankItemSlot& s : tabs[static_cast<std::size_t>(tab)].items) {
        if (s.slotId == slot) return &s;
    }
    return nullptr;
}

} // namespace game
} // namespace wowee
