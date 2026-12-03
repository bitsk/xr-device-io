// SPDX-License-Identifier: GPL-2.0-or-later
#include "../src/controller-management.hpp"
#include <cassert>

int main() {
    ControllerManagement radio;
    constexpr auto now=radio.second;
    using M=ControllerManagement;
    uint8_t tx[72]{};
    assert(!radio.start(3,M::discover,now));
    for(unsigned side : {0u,1u}) radio.pattern(side,32,0x11,now);
    assert(radio.start(3,M::discover,now));
    assert(!radio.start(1,M::forget,now));
    assert(radio.pack(tx)==0 && tx[2]==0x61 && tx[7]==5 && tx[8]==0x6f);
    radio.sent(0);
    assert(radio.pack(tx)==1 && tx[2]==0xe2 && tx[8]==0xf0);
    radio.sent(1);
    // A queued start does not establish a bond. Require a receiver report.
    assert(radio.hands[0].bond==0);
    radio.pattern(1,32,0x33,now+1);
    assert(radio.pack(tx)==0 && tx[7]==12 && tx[8]==0x76);
    radio.sent(0);
    assert(!radio.hands[0].deadline && !radio.hands[1].deadline);
    assert(!radio.start(3,M::forget,now+2));
    assert(radio.start(2,M::forget,now+2)); assert(radio.pack(tx)==1 && tx[7]==10);
    radio.sent(1); assert(radio.hands[1].bond==1);
    radio.pattern(1,32,0x11,now+3); assert(radio.hands[1].bond==0);
    assert(radio.start(1,M::discover,now+4)); radio.sent(0);
    radio.tick(now+4+radio.window); assert(radio.pack(tx)==0 && tx[7]==12);
    radio.tick(now+14+radio.window); radio.sent(0); assert(radio.pack(tx)==-1);
    radio.sample(0,2,now); assert(radio.hands[0].battery==5);
    radio.sample(0,12,now); assert(radio.hands[0].battery==100);
    radio.sample(0,15,now); assert(radio.hands[0].battery==-1);
}
