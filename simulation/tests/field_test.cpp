// Compare the actual native BrainConfig and Locator tables with the server's
// nominal same-name ground marks. This is not a pose estimation error metric.
#include "brain_config.h"
#include "locator.h"
#include <cassert>
#include <iostream>

struct Error { double mean, maximum; };

Error compare(const char* profile, FieldDimensions field, bool large) {
    BrainConfig config(nullptr);
    config.fieldDimensions=field;
    config.calcMapLines();
    config.calcMapMarkings();
    Locator locator;
    locator.init(field);
    assert(locator.fieldMarkers.size()==26 && config.mapMarkings.size()==26);
    // soccer_sim.py ground marker coordinates, in metres relative to centre.
    const double x=large?10.94:6.975, y=large?6.94:4.475;
    const double areaX=large?7.56:4.025, areaY=large?3.44:2.975;
    const double goalX=large?10.06:6.025, goalY=large?2.44:1.975;
    const double penalty=large?8.5:5., circle=large?1.94:1.475;
    Error e{};
    for (const auto& mark : config.mapMarkings) {
        const auto matches=std::count_if(locator.fieldMarkers.begin(),locator.fieldMarkers.end(),
            [&](const FieldMarker& m) {
                return m.type==mark.type.front() && m.x==mark.x && m.y==mark.y;
            });
        assert(matches==1);
        double a=0, b=0;
        switch (mark.name[0]) {
        case 'P': a=penalty; break;
        case 'X': b=circle; break;
        case 'L':
            if (mark.name.back()=='B') { a=x; b=y; }
            else if (mark.name.back()=='P') { a=areaX; b=areaY; }
            else { a=goalX; b=goalY; }
            break;
        case 'T':
            if (mark.name[1]=='M') b=y;
            else { a=x; b=mark.name.back()=='P' ? areaY : goalY; }
            break;
        default: assert(false);
        }
        const auto d=std::hypot(std::abs(mark.x)-a,std::abs(mark.y)-b);
        e.mean+=d/26.;
        e.maximum=std::max(e.maximum,d);
    }
    std::cout<<profile<<" vs "<<(large?"large":"middle")
             <<" mean="<<e.mean<<" m, max="<<e.maximum<<" m\n";
    return e;
}

int main() {
    assert(compare("rcap_large",FD_RCAP_LARGE,true).maximum < 1e-10);
    auto large=compare("rcap_large",FD_RCAP_LARGE,false);
    auto adult=compare("adult_size",FD_ADULTSIZE,false);
    assert(std::abs(large.mean-3.614658)<1e-6 && std::abs(large.maximum-4.668774)<1e-6);
    assert(std::abs(adult.mean-.096955)<1e-6 && std::abs(adult.maximum-.226385)<1e-6);
}
