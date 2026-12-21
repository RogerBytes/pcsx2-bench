// The bench (BozoEngine, tools/bench; 20/12, E13): a DMA transfer's digest, the same on both sides of the comparison
// (PCSX2's fork and the engine): its tag chain walked as the DMAC does, the data it moves hashed (FNV-1a 64, the tags'
// addresses left out: a heap laid out otherwise moves the same data), and for the GIF the image transfers in it
// (textures) hashed apart. Header-only, no dependency: the caller gives a reader of 16 bytes at an address.
#pragma once
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

namespace bench_dma
{
    struct Digest
    {
        uint64_t hash = 0xcbf29ce484222325ull;
        uint32_t qwords = 0, tags = 0;
        std::vector<std::pair<uint64_t, uint32_t>> images; // GIF: each IMAGE transfer's hash and qwords
    };

    inline void mix(uint64_t &h, const uint8_t *p, size_t n)
    {
        for (size_t i = 0; i < n; ++i)
        {
            h ^= p[i];
            h *= 0x100000001b3ull;
        }
    }

    // read(addr, out16): false when addr is not readable (the walk then stops). chain: the channel's CHCR MOD is
    // chain (1); madr/qwc the data before the first tag (QWC > 0 at the start), tadr the first tag.
    inline Digest walk(const std::function<bool(uint32_t, uint8_t *)> &read, bool chain, uint32_t madr, uint32_t qwc,
                       uint32_t tadr, bool gif)
    {
        Digest d;
        std::vector<uint8_t> data;
        auto take = [&](uint32_t at, uint32_t n) {
            uint8_t q[16];
            for (uint32_t i = 0; i < n && data.size() < (16u << 20); ++i)
            {
                if (!read(at + 16 * i, q))
                    return false;
                data.insert(data.end(), q, q + 16);
            }
            return true;
        };
        if (qwc)
            take(madr, qwc);
        if (chain)
        {
            uint32_t stack[2] = {}, sp = 0;
            uint32_t at = tadr;
            for (uint32_t guard = 0; guard < 8192; ++guard)
            {
                uint8_t t[16];
                if (!read(at, t))
                    break;
                uint64_t tag;
                std::memcpy(&tag, t, 8);
                const uint32_t n = static_cast<uint32_t>(tag & 0xFFFF), id = static_cast<uint32_t>((tag >> 28) & 7);
                const uint32_t addr = static_cast<uint32_t>((tag >> 32) & 0xFFFFFFF0u); // bit 31: the scratchpad
                ++d.tags;
                bool end = false;
                switch (id)
                {
                case 0: take(addr, n); end = true; break;                         // REFE
                case 1: take(at + 16, n); at = at + 16 + 16 * n; break;            // CNT
                case 2: take(at + 16, n); at = addr; break;                        // NEXT
                case 3: case 4: take(addr, n); at = at + 16; break;               // REF, REFS
                case 5:                                                           // CALL
                    take(at + 16, n);
                    if (sp < 2) stack[sp++] = at + 16 + 16 * n; else end = true;
                    at = addr;
                    break;
                case 6:                                                           // RET
                    take(at + 16, n);
                    if (sp) at = stack[--sp]; else end = true;
                    break;
                default: take(at + 16, n); end = true; break;                     // END
                }
                if (end || ((tag >> 31) & 1)) // END, or an IRQ tag: the DMAC stops there with TIE (assumed)
                    break;
            }
        }
        d.qwords = static_cast<uint32_t>(data.size() / 16);
        mix(d.hash, data.data(), data.size());
        if (gif)
        {
            size_t q = 0;
            const size_t total = data.size() / 16;
            while (q < total)
            {
                uint64_t lo, hi;
                std::memcpy(&lo, &data[16 * q], 8);
                std::memcpy(&hi, &data[16 * q + 8], 8);
                const uint32_t nloop = static_cast<uint32_t>(lo & 0x7FFF), flg = static_cast<uint32_t>((lo >> 58) & 3);
                uint32_t nreg = static_cast<uint32_t>((lo >> 60) & 0xF);
                if (nreg == 0) nreg = 16;
                ++q;
                size_t body = flg == 0 ? size_t(nloop) * nreg : flg == 1 ? (size_t(nloop) * nreg + 1) / 2 : nloop;
                if (q + body > total)
                    body = total - q;
                if (flg >= 2 && body)
                {
                    uint64_t h = 0xcbf29ce484222325ull;
                    mix(h, &data[16 * q], 16 * body);
                    d.images.push_back({h, static_cast<uint32_t>(body)});
                }
                q += body;
                (void)hi;
            }
        }
        return d;
    }
}
