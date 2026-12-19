#pragma once
#include "../boot/layout.h"
#include <fstream>
#include <stdexcept>
#include <vector>
#include <string>
namespace package {
inline std::vector<uint8_t> read(const std::string& path,unsigned limit) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    if(!in) throw std::runtime_error("无法打开文件 "+path);
    const auto n=in.tellg();
    if(n<=0 || n>std::streamoff(limit)) throw std::runtime_error("镜像为空或大于暂存区");
    std::vector<uint8_t> v(static_cast<size_t>(n));
    in.seekg(0);
    if(!in.read(reinterpret_cast<char*>(v.data()),n) || in.peek()!=std::ifstream::traits_type::eof())
        throw std::runtime_error("镜像大小发生变化");
    return v;
}
inline void check(const std::vector<uint8_t>& v,unsigned target,unsigned minor) {
    if(target>1 || minor<2 || minor>255) throw std::runtime_error("错误的目标槽或版本");
    if(v.size()>LIMIT_BYTES || v.size()<HEAD_OFFSET+24 || v.size()%8)
        throw std::runtime_error("镜像长度或对齐无效");
    const auto* h=v.data()+HEAD_OFFSET;
    if(get32(h+4)!=slot_base(target)) throw std::runtime_error("镜像链接地址与备用槽不符");
    const auto id=0x00010000u+(minor<<8);
    if(get32(h+12)!=id) throw std::runtime_error("镜像版本与升级计划不符");
    if(!image_valid(v.data(),static_cast<uint32_t>(v.size()),slot_base(target),id))
        throw std::runtime_error("镜像头、向量表或 CRC32C 错误，未发送升级数据");
}
}
