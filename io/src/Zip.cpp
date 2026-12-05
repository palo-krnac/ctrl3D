#include "Zip.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace ctrl3d::io {

namespace {

// --- DEFLATE ---------------------------------------------------------------

struct BitReader {
    const unsigned char* data;
    std::size_t size;
    std::size_t position = 0;
    std::uint32_t buffer = 0;
    int count = 0;
    bool failed = false;

    int bits(int need) {
        std::uint32_t value = buffer;
        while (count < need) {
            if (position >= size) {
                failed = true;
                return 0;
            }
            value |= static_cast<std::uint32_t>(data[position++]) << count;
            count += 8;
        }
        buffer = need >= 32 ? 0 : value >> need;
        count -= need;
        return static_cast<int>(value & ((1u << need) - 1u));
    }
};

constexpr int kMaxBits = 15;

// A canonical Huffman code: how many codes there are of each length, and the
// symbols in code order.
struct Huffman {
    short count[kMaxBits + 1] = {};
    short symbol[288] = {};

    // Returns false for an over-subscribed set of lengths.
    bool build(const short* lengths, int n) {
        for (short& c : count) {
            c = 0;
        }
        for (int i = 0; i < n; ++i) {
            ++count[lengths[i]];
        }
        int left = 1;
        for (int length = 1; length <= kMaxBits; ++length) {
            left <<= 1;
            left -= count[length];
            if (left < 0) {
                return false;
            }
        }
        short offsets[kMaxBits + 1];
        offsets[1] = 0;
        for (int length = 1; length < kMaxBits; ++length) {
            offsets[length + 1] = static_cast<short>(offsets[length] + count[length]);
        }
        for (int i = 0; i < n; ++i) {
            if (lengths[i] != 0) {
                symbol[offsets[lengths[i]]++] = static_cast<short>(i);
            }
        }
        return true;
    }

    int decode(BitReader& reader) const {
        int code = 0, first = 0, index = 0;
        for (int length = 1; length <= kMaxBits; ++length) {
            code |= reader.bits(1);
            if (reader.failed) {
                return -1;
            }
            const int c = count[length];
            if (code - c < first) {
                return symbol[index + (code - first)];
            }
            index += c;
            first += c;
            first <<= 1;
            code <<= 1;
        }
        return -1;
    }
};

bool inflateCodes(BitReader& reader, const Huffman& literals, const Huffman& distances,
                  std::string& out) {
    static const short lengthBase[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                         31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const short lengthExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                          2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const short distanceBase[30] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
                                           33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
                                           1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static const short distanceExtra[30] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                            6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    while (true) {
        int symbol = literals.decode(reader);
        if (symbol < 0) {
            return false;
        }
        if (symbol < 256) {
            out.push_back(static_cast<char>(symbol));
        } else if (symbol == 256) {
            return true;
        } else {
            symbol -= 257;
            if (symbol >= 29) {
                return false;
            }
            const int length = lengthBase[symbol] + reader.bits(lengthExtra[symbol]);
            const int code = distances.decode(reader);
            if (code < 0 || code >= 30) {
                return false;
            }
            const std::size_t distance =
                static_cast<std::size_t>(distanceBase[code]) +
                static_cast<std::size_t>(reader.bits(distanceExtra[code]));
            if (reader.failed || distance > out.size()) {
                return false;
            }
            const std::size_t from = out.size() - distance;
            for (int i = 0; i < length; ++i) {
                out.push_back(out[from + static_cast<std::size_t>(i)]);
            }
        }
    }
}

std::uint32_t le16(const unsigned char* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8);
}

std::uint32_t le32(const unsigned char* p) {
    return le16(p) | (le16(p + 2) << 16);
}

}  // namespace

bool inflate(const unsigned char* data, std::size_t size, std::string& out) {
    BitReader reader{data, size};
    Huffman fixedLiterals, fixedDistances;
    bool fixedReady = false;
    while (true) {
        const int last = reader.bits(1);
        const int type = reader.bits(2);
        if (reader.failed) {
            return false;
        }
        if (type == 0) {
            // Stored: skip to a byte boundary, then length and its complement.
            reader.buffer = 0;
            reader.count = 0;
            if (reader.position + 4 > size) {
                return false;
            }
            const std::uint32_t length = le16(data + reader.position);
            const std::uint32_t check = le16(data + reader.position + 2);
            reader.position += 4;
            if (length != (~check & 0xFFFFu) || reader.position + length > size) {
                return false;
            }
            out.append(reinterpret_cast<const char*>(data + reader.position), length);
            reader.position += length;
        } else if (type == 1) {
            if (!fixedReady) {
                short lengths[288];
                for (int i = 0; i < 144; ++i) lengths[i] = 8;
                for (int i = 144; i < 256; ++i) lengths[i] = 9;
                for (int i = 256; i < 280; ++i) lengths[i] = 7;
                for (int i = 280; i < 288; ++i) lengths[i] = 8;
                fixedLiterals.build(lengths, 288);
                for (int i = 0; i < 30; ++i) lengths[i] = 5;
                fixedDistances.build(lengths, 30);
                fixedReady = true;
            }
            if (!inflateCodes(reader, fixedLiterals, fixedDistances, out)) {
                return false;
            }
        } else if (type == 2) {
            static const short order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            const int literalCount = reader.bits(5) + 257;
            const int distanceCount = reader.bits(5) + 1;
            const int codeCount = reader.bits(4) + 4;
            if (reader.failed || literalCount > 286 || distanceCount > 30) {
                return false;
            }
            short lengths[320] = {};
            for (int i = 0; i < codeCount; ++i) {
                lengths[order[i]] = static_cast<short>(reader.bits(3));
            }
            Huffman lengthCode;
            if (!lengthCode.build(lengths, 19)) {
                return false;
            }
            int index = 0;
            short all[320] = {};
            while (index < literalCount + distanceCount) {
                const int symbol = lengthCode.decode(reader);
                if (symbol < 0) {
                    return false;
                }
                if (symbol < 16) {
                    all[index++] = static_cast<short>(symbol);
                    continue;
                }
                short repeated = 0;
                int times = 0;
                if (symbol == 16) {
                    if (index == 0) {
                        return false;
                    }
                    repeated = all[index - 1];
                    times = 3 + reader.bits(2);
                } else if (symbol == 17) {
                    times = 3 + reader.bits(3);
                } else {
                    times = 11 + reader.bits(7);
                }
                if (reader.failed || index + times > literalCount + distanceCount) {
                    return false;
                }
                while (times-- > 0) {
                    all[index++] = repeated;
                }
            }
            if (all[256] == 0) {
                return false;  // no end-of-block code
            }
            Huffman literals, distances;
            if (!literals.build(all, literalCount) || !distances.build(all + literalCount, distanceCount)) {
                return false;
            }
            if (!inflateCodes(reader, literals, distances, out)) {
                return false;
            }
        } else {
            return false;
        }
        if (last != 0) {
            return true;
        }
    }
}

// --- ZIP ---------------------------------------------------------------------

bool ZipArchive::open(const std::string& path, std::string& error) {
    std::ifstream file(std::filesystem::path(std::u8string(path.begin(), path.end())),
                       std::ios::binary);
    if (!file) {
        error = "the file could not be opened";
        return false;
    }
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),
                                     std::istreambuf_iterator<char>());
    return openBytes(std::move(bytes), error);
}

bool ZipArchive::openBytes(std::vector<unsigned char> bytes, std::string& error) {
    m_bytes = std::move(bytes);
    m_entries.clear();
    const std::size_t size = m_bytes.size();
    // The end-of-central-directory record sits at the end, before an optional comment.
    std::size_t end = std::string::npos;
    if (size >= 22) {
        const std::size_t lowest = size > 22 + 65535 ? size - 22 - 65535 : 0;
        for (std::size_t i = size - 22 + 1; i-- > lowest;) {
            if (le32(&m_bytes[i]) == 0x06054b50u) {
                end = i;
                break;
            }
        }
    }
    if (end == std::string::npos) {
        error = "this is not a ZIP archive";
        return false;
    }
    const std::size_t count = le16(&m_bytes[end + 10]);
    std::size_t offset = le32(&m_bytes[end + 16]);
    for (std::size_t i = 0; i < count; ++i) {
        if (offset + 46 > size || le32(&m_bytes[offset]) != 0x02014b50u) {
            error = "the ZIP directory is damaged";
            return false;
        }
        Entry entry;
        entry.method = le16(&m_bytes[offset + 10]);
        entry.compressedSize = le32(&m_bytes[offset + 20]);
        entry.size = le32(&m_bytes[offset + 24]);
        const std::size_t nameLength = le16(&m_bytes[offset + 28]);
        const std::size_t extraLength = le16(&m_bytes[offset + 30]);
        const std::size_t commentLength = le16(&m_bytes[offset + 32]);
        entry.headerOffset = le32(&m_bytes[offset + 42]);
        if (offset + 46 + nameLength > size) {
            error = "the ZIP directory is damaged";
            return false;
        }
        const std::string name(reinterpret_cast<const char*>(&m_bytes[offset + 46]), nameLength);
        m_entries[name] = entry;
        offset += 46 + nameLength + extraLength + commentLength;
    }
    return true;
}

std::vector<std::string> ZipArchive::names() const {
    std::vector<std::string> names;
    for (const auto& [name, entry] : m_entries) {
        names.push_back(name);
    }
    return names;
}

bool ZipArchive::read(const std::string& name, std::string& content, std::string& error) const {
    content.clear();
    const auto found = m_entries.find(name);
    if (found == m_entries.end()) {
        error = "the archive has no entry " + name;
        return false;
    }
    const Entry& entry = found->second;
    const std::size_t size = m_bytes.size();
    if (entry.headerOffset + 30 > size || le32(&m_bytes[entry.headerOffset]) != 0x04034b50u) {
        error = "the archive is damaged at " + name;
        return false;
    }
    const std::size_t start = entry.headerOffset + 30 + le16(&m_bytes[entry.headerOffset + 26]) +
                              le16(&m_bytes[entry.headerOffset + 28]);
    if (start + entry.compressedSize > size) {
        error = "the archive is damaged at " + name;
        return false;
    }
    if (entry.method == 0) {
        content.assign(reinterpret_cast<const char*>(&m_bytes[0]) + start, entry.compressedSize);
        return true;
    }
    if (entry.method == 8) {
        content.reserve(entry.size);
        if (!inflate(m_bytes.data() + start, entry.compressedSize, content)) {
            error = "the archive entry " + name + " could not be unpacked";
            return false;
        }
        return true;
    }
    error = "the archive entry " + name + " uses an unsupported compression";
    return false;
}

}  // namespace ctrl3d::io
