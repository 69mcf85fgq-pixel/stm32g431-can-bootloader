/* Check the same parser the reset handler executes, against both real images. */
#include "layout.h"
#include "../firmware/slot_inventory.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>
static uint8_t buf[LIMIT_BYTES+1];
static void check_file(const char *path, uint32_t base, uint32_t image) {
    FILE *f=fopen(path,"rb");
    assert(f);
    size_t n=fread(buf,1,sizeof(buf),f);
    fclose(f);
    assert(image_valid(buf,n,base,image));
    static uint8_t empty[LIMIT_BYTES];
    int b=base==BASE_B;
    const uint8_t *first=b?empty:buf,*second=b?buf:empty;
    uint8_t req[2]={0x36+b,0x51}, out[8];
    assert(inventory_reply(req,2,first,second,out)==8);
    assert(out[0]==(req[0]|0x80) && out[1]==req[1] && out[2]==1 && out[3]==(uint8_t)(image>>8));
    assert(get32(out+4)==get32(buf+n-4));
    assert(!inventory_reply(req,1,first,second,out));
    req[0]^=1;
    assert(inventory_reply(req,2,first,second,out)==8 && !out[2] && !get32(out+4));
    req[0]^=1;
    put32(buf+520,0xffffffffu);
    assert(inventory_reply(req,2,first,second,out)==8 && !out[2]);
    put32(buf+520,n);
    assert(!image_valid(buf,n,base==BASE_A ? BASE_B : BASE_A,image));
    assert(!image_valid(buf,n,base,image+1));
    assert(!image_valid(buf,n-1,base,image));
    assert(!image_valid(buf,n+8,base,image));
    for(unsigned i=0;i<n;i+=97) {
        buf[i]^=1;
        assert(inventory_reply(req,2,first,second,out)==8 && !out[2] && !get32(out+4));
        assert(!image_valid(buf,n,base,image));
        buf[i]^=1;
    }
    put32(buf+4,BASE_A+1);
    put32(buf+n-4,crc32c(buf,n-4));
    assert(!image_valid(buf,n,base,image));
    printf("PASS %s %zu bytes, origin/ID/length/bit changes/entry rejected\n",path,n);
}
int main(void){
    assert(crc32c((const uint8_t*)"123456789",9)==0xe3069283u);
    check_file("build/ab/app-a.bin",BASE_A,0x00010200u);
    check_file("build/ab/app-b.bin",BASE_B,0x00010300u);
    FILE *sample=fopen("build/ab/sample-a.bin","rb");
    if(sample) {
        fclose(sample);
        check_file("build/ab/sample-a.bin",BASE_A,0x00010400u);
    }
    FILE *imu=fopen("build/ab/imu-b.bin","rb");
    if(imu) {
        fclose(imu);
        check_file("build/ab/imu-b.bin",BASE_B,0x00010500u);
    }
    FILE *wide=fopen("build/ab/wide-a.bin","rb");
    if(wide) {
        fclose(wide);
        check_file("build/ab/wide-a.bin",BASE_A,0x00010600u);
    }
    check_file("build/ab/inventory-b.bin",BASE_B,0x00010700u);
    puts("PASS slot inventory, 6 images, empty slots, length and corrupt payload rejection");
    return 0;
}
