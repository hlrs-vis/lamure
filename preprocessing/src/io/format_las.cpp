#include <lamure/pre/io/format_las.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

#ifdef LAMURE_HAVE_LASZIP
#include <laszip/laszip_api.h>
#endif

namespace lamure { namespace pre {
namespace {
template<class T> T read_value(std::ifstream &in)
{
    T value;
    in.read(reinterpret_cast<char *>(&value), sizeof(value));
    if(!in) throw std::runtime_error("Invalid or truncated LAS file");
    return value;
}

uint8_t color8(uint16_t value) { return static_cast<uint8_t>((value + 128) / 257); }
}

void format_las::read(const std::string &filename, surfel_callback_function callback)
{
    const std::string ext = filename.substr(filename.find_last_of('.') == std::string::npos ? filename.size() : filename.find_last_of('.'));
    if(ext == ".laz") {
#ifdef LAMURE_HAVE_LASZIP
        laszip_POINTER reader = nullptr;
        laszip_BOOL compressed = 0;
        laszip_header *header = nullptr;
        laszip_point *point = nullptr;
        if(laszip_create(&reader) || laszip_open_reader(reader, filename.c_str(), &compressed) || laszip_get_header_pointer(reader, &header))
            throw std::runtime_error("Could not open LAZ file: " + filename);
        try {
            const bool has_rgb = header->point_data_format == 2 || header->point_data_format == 3 || header->point_data_format == 5 || header->point_data_format == 7 || header->point_data_format == 8 || header->point_data_format == 10;
            const uint64_t count = header->number_of_point_records ? header->number_of_point_records : header->extended_number_of_point_records;
            for(uint64_t i = 0; i < count; ++i) {
                if(laszip_read_point(reader) || laszip_get_point_pointer(reader, &point)) throw std::runtime_error("Error reading LAZ point data");
                vec3b color(179);
                if(has_rgb) color = vec3b(color8(point->rgb[0]), color8(point->rgb[1]), color8(point->rgb[2]));
                callback(surfel(vec3r(point->X * header->x_scale_factor + header->x_offset,
                                      point->Y * header->y_scale_factor + header->y_offset,
                                      point->Z * header->z_scale_factor + header->z_offset), color));
            }
            laszip_close_reader(reader);
            laszip_destroy(reader);
        } catch(...) { laszip_close_reader(reader); laszip_destroy(reader); throw; }
        return;
#else
        throw std::runtime_error("LAZ support requires LASzip; rebuild with LASzip installed");
#endif
    }

    std::ifstream in(filename.c_str(), std::ios::binary);
    if(!in) throw std::runtime_error("Could not open LAS file: " + filename);
    char signature[4]; in.read(signature, 4);
    if(!in || signature[0] != 'L' || signature[1] != 'A' || signature[2] != 'S' || signature[3] != 'F')
        throw std::runtime_error("Invalid LAS signature: " + filename);
    in.seekg(24);
    const uint8_t major = read_value<uint8_t>(in), minor = read_value<uint8_t>(in);
    (void)major; (void)minor;
    in.seekg(94);
    const uint16_t header_size = read_value<uint16_t>(in);
    const uint32_t point_offset = read_value<uint32_t>(in);
    const uint32_t vlr_count = read_value<uint32_t>(in);
    const uint8_t format = read_value<uint8_t>(in) & 0x3f;
    const uint16_t record_length = read_value<uint16_t>(in);
    uint64_t point_count = read_value<uint32_t>(in);
    if(minor >= 4) { in.seekg(247); point_count = read_value<uint64_t>(in); }
    in.seekg(131);
    const double sx = read_value<double>(in), sy = read_value<double>(in), sz = read_value<double>(in);
    const double ox = read_value<double>(in), oy = read_value<double>(in), oz = read_value<double>(in);
    if(format > 10 || record_length < 20 || point_offset < header_size || sx == 0 || sy == 0 || sz == 0)
        throw std::runtime_error("Unsupported or malformed LAS point layout");
    const bool rgb = format == 2 || format == 3 || format == 5 || format == 7 || format == 8 || format == 10;
    const size_t rgb_offset = (format <= 3 ? (format == 2 ? 20 : 28) : (format == 5 ? 28 : 30));
    in.seekg(point_offset);
    std::vector<char> record(record_length);
    for(uint64_t i = 0; i < point_count; ++i) {
        in.read(record.data(), record.size());
        if(!in) throw std::runtime_error("Truncated LAS point data");
        int32_t x, y, z; std::memcpy(&x, record.data(), 4); std::memcpy(&y, record.data()+4, 4); std::memcpy(&z, record.data()+8, 4);
        vec3b color(179);
        if(rgb && rgb_offset + 6 <= record.size()) {
            uint16_t r,g,b; std::memcpy(&r,record.data()+rgb_offset,2); std::memcpy(&g,record.data()+rgb_offset+2,2); std::memcpy(&b,record.data()+rgb_offset+4,2);
            color = vec3b(color8(r), color8(g), color8(b));
        }
        callback(surfel(vec3r(x*sx+ox, y*sy+oy, z*sz+oz), color));
    }
    (void)vlr_count;
}

void format_las::write(const std::string &, buffer_callback_function)
{ throw std::runtime_error("LAS writing is not implemented"); }
} }
