#pragma once

#include <map>
#include <string>
#include <vector>

namespace ctrl3d::io {

// A minimal reader for ZIP archives with stored or deflated entries, enough
// for FreeCAD documents. No encryption, no ZIP64.
class ZipArchive {
public:
    // Reads the whole archive into memory. False when it is not a ZIP file.
    bool open(const std::string& path, std::string& error);
    bool openBytes(std::vector<unsigned char> bytes, std::string& error);

    std::vector<std::string> names() const;
    bool contains(const std::string& name) const { return m_entries.count(name) != 0; }
    // The uncompressed content of an entry. False when it is missing or damaged.
    bool read(const std::string& name, std::string& content, std::string& error) const;

private:
    struct Entry {
        unsigned method = 0;
        std::size_t compressedSize = 0;
        std::size_t size = 0;
        std::size_t headerOffset = 0;
    };
    std::vector<unsigned char> m_bytes;
    std::map<std::string, Entry> m_entries;
};

// Inflates raw DEFLATE data (RFC 1951). False when the data is damaged.
bool inflate(const unsigned char* data, std::size_t size, std::string& out);

}  // namespace ctrl3d::io
