#include "package_check.hpp"
#include <cstdio>
#include <cassert>
int main(){
    struct Spec{const char* file; unsigned slot,minor;};
    const Spec cases[]={{"app-a",0,2},{"app-b",1,3},{"sample-a",0,4},{"imu-b",1,5},{"wide-a",0,6},{"inventory-b",1,7}};
    unsigned rejected=0;
    for(auto s:cases){
        auto v=package::read(std::string("build/ab/")+s.file+".bin",LIMIT_BYTES);
        package::check(v,s.slot,s.minor);
        auto reject=[&](unsigned target,unsigned ver){
            try {package::check(v,target,ver);} catch(const std::runtime_error&){++rejected;return;}
            throw std::runtime_error("invalid package accepted");
        };
        reject(s.slot^1,s.minor);
        reject(s.slot,s.minor+1);
        for(size_t i:{size_t(0),size_t(512),v.size()/2,v.size()-1}){
            v[i]^=4; reject(s.slot,s.minor);v[i]^=4;
        }
        auto saved=v;
        // Even freshly computed CRCs must not bypass vector or length checks.
        for(unsigned off:{0u,4u,520u}){
            put32(v.data()+off,0);
            put32(v.data()+v.size()-4,crc32c(v.data(),v.size()-4));
            reject(s.slot,s.minor);
            v=saved;
        }
        v.resize(v.size()-8);reject(s.slot,s.minor);
        v.resize(15);reject(s.slot,s.minor);
        std::printf("PASS %s v1.%u %c %zu bytes\n",s.file,s.minor,'A'+s.slot,saved.size());
    }
    std::printf("PASS %u invalid cases rejected before transfer. Offline only.\n",rejected);
}
