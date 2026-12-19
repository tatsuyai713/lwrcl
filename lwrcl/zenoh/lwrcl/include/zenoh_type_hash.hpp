#ifndef LWRCL_ZENOH_TYPE_HASH_HPP_
#define LWRCL_ZENOH_TYPE_HASH_HPP_

// Runtime computation of REP-2016 "RIHS01" type hashes for rmw_zenoh_cpp
// wire compatibility.
//
// idlc (Cyclone DDS C++ generator) embeds the XTypes TypeMapping/TypeInformation
// of every generated type into TopicTraits<T>::type_map_blob()/type_info_blob().
// The complete TypeObjects in that blob carry member names, member types,
// bounds and the names of nested types, which is everything ROS 2 needs to
// build a type_description_interfaces/TypeDescription. The hash is then the
// SHA-256 of that description serialized as JSON, exactly like
// rosidl_generator_type_description does.
//
// Because the information comes from the generated code itself, the hash is
// available for any idlc-generated type, including user-defined messages and
// services; no pre-generated table is needed.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "dds/topic/TopicTraits.hpp"

namespace lwrcl
{
  namespace zenoh_compat
  {
    inline const std::string &unknown_type_hash()
    {
      static const std::string kUnknown =
          "RIHS01_0000000000000000000000000000000000000000000000000000000000000000";
      return kUnknown;
    }

    namespace type_hash_detail
    {
      // ------------------------------------------------------------------
      // SHA-256 (FIPS 180-4)
      // ------------------------------------------------------------------
      class Sha256
      {
      public:
        Sha256() { reset(); }

        void update(const uint8_t *data, size_t len)
        {
          for (size_t i = 0; i < len; ++i)
          {
            buffer_[buffer_len_++] = data[i];
            if (buffer_len_ == 64)
            {
              transform(buffer_.data());
              bit_len_ += 512;
              buffer_len_ = 0;
            }
          }
        }

        void update(const std::string &s)
        {
          update(reinterpret_cast<const uint8_t *>(s.data()), s.size());
        }

        std::array<uint8_t, 32> finish()
        {
          uint64_t total_bits = bit_len_ + static_cast<uint64_t>(buffer_len_) * 8u;
          uint8_t pad = 0x80;
          update(&pad, 1);
          uint8_t zero = 0x00;
          while (buffer_len_ != 56)
          {
            update(&zero, 1);
          }
          uint8_t len_be[8];
          for (int i = 0; i < 8; ++i)
          {
            len_be[7 - i] = static_cast<uint8_t>(total_bits >> (8 * i));
          }
          update(len_be, 8);

          std::array<uint8_t, 32> out{};
          for (int i = 0; i < 8; ++i)
          {
            out[4 * i + 0] = static_cast<uint8_t>(state_[i] >> 24);
            out[4 * i + 1] = static_cast<uint8_t>(state_[i] >> 16);
            out[4 * i + 2] = static_cast<uint8_t>(state_[i] >> 8);
            out[4 * i + 3] = static_cast<uint8_t>(state_[i]);
          }
          reset();
          return out;
        }

      private:
        static uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

        void reset()
        {
          state_ = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                    0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
          bit_len_ = 0;
          buffer_len_ = 0;
        }

        void transform(const uint8_t *chunk)
        {
          static const uint32_t k[64] = {
              0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
              0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
              0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
              0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
              0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
              0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
              0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
              0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

          uint32_t w[64];
          for (int i = 0; i < 16; ++i)
          {
            w[i] = (static_cast<uint32_t>(chunk[4 * i]) << 24) |
                   (static_cast<uint32_t>(chunk[4 * i + 1]) << 16) |
                   (static_cast<uint32_t>(chunk[4 * i + 2]) << 8) |
                   static_cast<uint32_t>(chunk[4 * i + 3]);
          }
          for (int i = 16; i < 64; ++i)
          {
            uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
          }

          uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
          uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
          for (int i = 0; i < 64; ++i)
          {
            uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            uint32_t ch = (e & f) ^ (~e & g);
            uint32_t t1 = h + s1 + ch + k[i] + w[i];
            uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = s0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
          }
          state_[0] += a;
          state_[1] += b;
          state_[2] += c;
          state_[3] += d;
          state_[4] += e;
          state_[5] += f;
          state_[6] += g;
          state_[7] += h;
        }

        std::array<uint32_t, 8> state_{};
        std::array<uint8_t, 64> buffer_{};
        size_t buffer_len_ = 0;
        uint64_t bit_len_ = 0;
      };

      // ------------------------------------------------------------------
      // ROS 2 type description (type_description_interfaces)
      // ------------------------------------------------------------------
      // rosidl FieldType ids
      enum : uint8_t
      {
        FT_NESTED = 1,
        FT_INT8 = 2,
        FT_UINT8 = 3,
        FT_INT16 = 4,
        FT_UINT16 = 5,
        FT_INT32 = 6,
        FT_UINT32 = 7,
        FT_INT64 = 8,
        FT_UINT64 = 9,
        FT_FLOAT = 10,
        FT_DOUBLE = 11,
        FT_LONG_DOUBLE = 12,
        FT_CHAR = 13,
        FT_WCHAR = 14,
        FT_BOOLEAN = 15,
        FT_BYTE = 16,
        FT_STRING = 17,
        FT_WSTRING = 18,
        FT_BOUNDED_STRING = 21,
        FT_BOUNDED_WSTRING = 22,
        FT_ARRAY_OFFSET = 48,
        FT_BOUNDED_SEQUENCE_OFFSET = 96,
        FT_UNBOUNDED_SEQUENCE_OFFSET = 144,
      };

      struct FieldType
      {
        unsigned type_id = 0;
        uint64_t capacity = 0;
        uint64_t string_capacity = 0;
        std::string nested_type_name;
      };

      struct Field
      {
        std::string name;
        FieldType type;
      };

      struct TypeDescription
      {
        std::string type_name;
        std::vector<Field> fields;
      };

      using TypeDescriptionMap = std::map<std::string, TypeDescription>;

      inline void append_json_string(std::string &out, const std::string &s)
      {
        out += '"';
        for (unsigned char c : s)
        {
          switch (c)
          {
          case '"': out += "\\\""; break;
          case '\\': out += "\\\\"; break;
          case '\n': out += "\\n"; break;
          case '\r': out += "\\r"; break;
          case '\t': out += "\\t"; break;
          default:
            if (c < 0x20 || c >= 0x7f)
            {
              char buf[8];
              std::snprintf(buf, sizeof(buf), "\\u%04x", c);
              out += buf;
            }
            else
            {
              out += static_cast<char>(c);
            }
          }
        }
        out += '"';
      }

      // Same layout as Python json.dumps(..., separators=(", ", ": ")) on the
      // dict built by rosidl_generator_type_description (default values excluded).
      inline void append_json(std::string &out, const TypeDescription &td)
      {
        out += "{\"type_name\": ";
        append_json_string(out, td.type_name);
        out += ", \"fields\": [";
        for (size_t i = 0; i < td.fields.size(); ++i)
        {
          const Field &f = td.fields[i];
          if (i) out += ", ";
          out += "{\"name\": ";
          append_json_string(out, f.name);
          out += ", \"type\": {\"type_id\": ";
          out += std::to_string(f.type.type_id);
          out += ", \"capacity\": ";
          out += std::to_string(f.type.capacity);
          out += ", \"string_capacity\": ";
          out += std::to_string(f.type.string_capacity);
          out += ", \"nested_type_name\": ";
          append_json_string(out, f.type.nested_type_name);
          out += "}}";
        }
        out += "]}";
      }

      // JSON document hashed by RIHS01 (also handy for debugging mismatches).
      inline std::string description_json(const std::string &top_name, const TypeDescriptionMap &types)
      {
        auto top = types.find(top_name);
        if (top == types.end())
        {
          throw std::runtime_error("type description not found: " + top_name);
        }

        // Collect transitively referenced types, sorted by name.
        std::set<std::string> referenced;
        std::vector<const TypeDescription *> stack{&top->second};
        while (!stack.empty())
        {
          const TypeDescription *td = stack.back();
          stack.pop_back();
          for (const Field &f : td->fields)
          {
            const std::string &n = f.type.nested_type_name;
            if (n.empty() || n == top_name || !referenced.insert(n).second) continue;
            auto it = types.find(n);
            if (it == types.end())
            {
              throw std::runtime_error("referenced type description not found: " + n);
            }
            stack.push_back(&it->second);
          }
        }

        std::string json = "{\"type_description\": ";
        append_json(json, top->second);
        json += ", \"referenced_type_descriptions\": [";
        bool first = true;
        for (const std::string &n : referenced)
        {
          if (!first) json += ", ";
          first = false;
          append_json(json, types.at(n));
        }
        json += "]}";
        return json;
      }

      inline std::string rihs01(const std::string &top_name, const TypeDescriptionMap &types)
      {
        const std::string json = description_json(top_name, types);
        Sha256 sha;
        sha.update(json);
        const auto digest = sha.finish();
        static const char *hex = "0123456789abcdef";
        std::string out = "RIHS01_";
        for (uint8_t b : digest)
        {
          out += hex[b >> 4];
          out += hex[b & 0x0f];
        }
        return out;
      }

      // "pkg::msg::dds_::Name_" / "pkg::msg::Name" -> "pkg/msg/Name"
      inline std::string to_ros_type_name(const std::string &scoped)
      {
        std::vector<std::string> parts;
        size_t start = 0;
        while (start <= scoped.size())
        {
          size_t sep = scoped.find("::", start);
          std::string p = scoped.substr(start, sep == std::string::npos ? std::string::npos : sep - start);
          if (!p.empty()) parts.push_back(p);
          if (sep == std::string::npos) break;
          start = sep + 2;
        }
        bool had_dds = false;
        std::vector<std::string> kept;
        for (const auto &p : parts)
        {
          if (p == "dds_")
          {
            had_dds = true;
            continue;
          }
          kept.push_back(p);
        }
        if (had_dds && !kept.empty() && kept.back().size() > 1 && kept.back().back() == '_')
        {
          kept.back().pop_back();
        }
        std::string out;
        for (size_t i = 0; i < kept.size(); ++i)
        {
          if (i) out += '/';
          out += kept[i];
        }
        return out;
      }

      // ------------------------------------------------------------------
      // XTypes (XCDR2, little endian) TypeObject reader
      // ------------------------------------------------------------------
      enum : uint8_t
      {
        TK_NONE = 0x00,
        TK_BOOLEAN = 0x01,
        TK_BYTE = 0x02,
        TK_INT16 = 0x03,
        TK_INT32 = 0x04,
        TK_INT64 = 0x05,
        TK_UINT16 = 0x06,
        TK_UINT32 = 0x07,
        TK_UINT64 = 0x08,
        TK_FLOAT32 = 0x09,
        TK_FLOAT64 = 0x0A,
        TK_FLOAT128 = 0x0B,
        TK_INT8 = 0x0C,
        TK_UINT8 = 0x0D,
        TK_CHAR8 = 0x10,
        TK_CHAR16 = 0x11,
        TK_ALIAS = 0x30,
        TK_ENUM = 0x40,
        TK_STRUCTURE = 0x51,
        TI_STRING8_SMALL = 0x70,
        TI_STRING8_LARGE = 0x71,
        TI_STRING16_SMALL = 0x72,
        TI_STRING16_LARGE = 0x73,
        TI_PLAIN_SEQUENCE_SMALL = 0x80,
        TI_PLAIN_SEQUENCE_LARGE = 0x81,
        TI_PLAIN_ARRAY_SMALL = 0x90,
        TI_PLAIN_ARRAY_LARGE = 0x91,
        EK_MINIMAL = 0xF1,
        EK_COMPLETE = 0xF2,
      };

      class Reader
      {
      public:
        Reader(const uint8_t *data, size_t size) : data_(data), size_(size) {}

        size_t pos() const { return pos_; }
        bool at_end() const { return pos_ >= size_; }

        void seek(size_t p)
        {
          if (p > size_) throw std::runtime_error("type blob: seek out of range");
          pos_ = p;
        }

        void align(size_t a) { seek((pos_ + a - 1) & ~(a - 1)); }

        uint8_t u8()
        {
          need(1);
          return data_[pos_++];
        }

        uint16_t u16()
        {
          align(2);
          need(2);
          uint16_t v = static_cast<uint16_t>(data_[pos_] | (data_[pos_ + 1] << 8));
          pos_ += 2;
          return v;
        }

        uint32_t u32()
        {
          align(4);
          need(4);
          uint32_t v = static_cast<uint32_t>(data_[pos_]) |
                       (static_cast<uint32_t>(data_[pos_ + 1]) << 8) |
                       (static_cast<uint32_t>(data_[pos_ + 2]) << 16) |
                       (static_cast<uint32_t>(data_[pos_ + 3]) << 24);
          pos_ += 4;
          return v;
        }

        // DHEADER: returns the end offset of the delimited object.
        size_t dheader()
        {
          uint32_t len = u32();
          size_t end = pos_ + len;
          if (end > size_) throw std::runtime_error("type blob: DHEADER out of range");
          return end;
        }

        std::string str()
        {
          uint32_t len = u32();
          need(len);
          std::string s(reinterpret_cast<const char *>(data_ + pos_), len);
          pos_ += len;
          while (!s.empty() && s.back() == '\0') s.pop_back();
          return s;
        }

        // @optional member of an XCDR2 final/appendable struct whose type is
        // delimited (appendable struct or sequence of non-primitives).
        void skip_optional_delimited()
        {
          if (u8() != 0)
          {
            seek(dheader());
          }
        }

      private:
        void need(size_t n) const
        {
          if (pos_ + n > size_) throw std::runtime_error("type blob: truncated");
        }

        const uint8_t *data_;
        size_t size_;
        size_t pos_ = 0;
      };

      using EquivalenceHash = std::array<uint8_t, 14>;

      struct HashKey
      {
        size_t operator()(const EquivalenceHash &h) const
        {
          size_t v = 0;
          for (uint8_t b : h) v = v * 131u + b;
          return v;
        }
      };

      struct TypeIdentifier
      {
        uint8_t kind = TK_NONE;
        uint32_t string_bound = 0;
        uint32_t sequence_bound = 0;
        std::vector<uint32_t> array_dims;
        std::shared_ptr<TypeIdentifier> element;
        EquivalenceHash hash{};
      };

      inline TypeIdentifier read_type_identifier(Reader &r)
      {
        TypeIdentifier t;
        t.kind = r.u8();
        auto read_collection_header = [&r]() {
          (void)r.u8();  // equiv_kind
          (void)r.u16(); // element_flags
        };
        switch (t.kind)
        {
        case TI_STRING8_SMALL:
        case TI_STRING16_SMALL:
          t.string_bound = r.u8();
          break;
        case TI_STRING8_LARGE:
        case TI_STRING16_LARGE:
          t.string_bound = r.u32();
          break;
        case TI_PLAIN_SEQUENCE_SMALL:
          read_collection_header();
          t.sequence_bound = r.u8();
          t.element = std::make_shared<TypeIdentifier>(read_type_identifier(r));
          break;
        case TI_PLAIN_SEQUENCE_LARGE:
          read_collection_header();
          t.sequence_bound = r.u32();
          t.element = std::make_shared<TypeIdentifier>(read_type_identifier(r));
          break;
        case TI_PLAIN_ARRAY_SMALL:
        {
          read_collection_header();
          uint32_t n = r.u32();
          for (uint32_t i = 0; i < n; ++i) t.array_dims.push_back(r.u8());
          t.element = std::make_shared<TypeIdentifier>(read_type_identifier(r));
          break;
        }
        case TI_PLAIN_ARRAY_LARGE:
        {
          read_collection_header();
          uint32_t n = r.u32();
          for (uint32_t i = 0; i < n; ++i) t.array_dims.push_back(r.u32());
          t.element = std::make_shared<TypeIdentifier>(read_type_identifier(r));
          break;
        }
        case EK_MINIMAL:
        case EK_COMPLETE:
          for (auto &b : t.hash) b = r.u8();
          break;
        case TK_NONE:
        case TK_BOOLEAN:
        case TK_BYTE:
        case TK_INT16:
        case TK_INT32:
        case TK_INT64:
        case TK_UINT16:
        case TK_UINT32:
        case TK_UINT64:
        case TK_FLOAT32:
        case TK_FLOAT64:
        case TK_FLOAT128:
        case TK_INT8:
        case TK_UINT8:
        case TK_CHAR8:
        case TK_CHAR16:
          break;
        default:
          throw std::runtime_error("type blob: unsupported TypeIdentifier kind " + std::to_string(t.kind));
        }
        return t;
      }

      struct CompleteType
      {
        uint8_t kind = TK_NONE;
        std::string name;
        std::vector<std::pair<std::string, TypeIdentifier>> members;
        TypeIdentifier alias_target;
      };

      using CompleteTypeMap = std::unordered_map<EquivalenceHash, CompleteType, HashKey>;

      // CompleteTypeDetail: ann_builtin(opt), ann_custom(opt), type_name
      inline std::string read_complete_type_detail(Reader &r)
      {
        r.skip_optional_delimited();
        r.skip_optional_delimited();
        return r.str();
      }

      inline CompleteType read_complete_type_object(Reader &r)
      {
        CompleteType ct;
        ct.kind = r.u8();
        if (ct.kind == TK_STRUCTURE)
        {
          (void)r.u16(); // struct_flags
          size_t header_end = r.dheader();
          TypeIdentifier base = read_type_identifier(r);
          if (base.kind != TK_NONE)
          {
            throw std::runtime_error("type blob: struct inheritance is not supported by ROS 2");
          }
          ct.name = read_complete_type_detail(r);
          r.seek(header_end);

          size_t members_end = r.dheader();
          uint32_t count = r.u32();
          for (uint32_t i = 0; i < count; ++i)
          {
            size_t member_end = r.dheader();
            (void)r.u32(); // member_id
            (void)r.u16(); // member_flags
            TypeIdentifier type = read_type_identifier(r);
            std::string name = r.str();
            // ROS field names never end with '_'; IDL generated with a keyword field renamed
            // `sequence_` (instead of the IDL escape `_sequence`) still describes ROS's `sequence`.
            if (name.size() > 1 && name.back() == '_') name.pop_back();
            ct.members.emplace_back(std::move(name), std::move(type));
            r.seek(member_end);
          }
          r.seek(members_end);
        }
        else if (ct.kind == TK_ALIAS)
        {
          (void)r.u16(); // alias_flags
          size_t header_end = r.dheader();
          ct.name = read_complete_type_detail(r);
          r.seek(header_end);
          size_t body_end = r.dheader();
          (void)r.u16(); // related_flags
          ct.alias_target = read_type_identifier(r);
          r.seek(body_end);
        }
        // Other kinds (enum, union, ...) are kept with their kind only; ROS 2
        // interfaces cannot use them, so referencing one is reported later.
        return ct;
      }

      // TypeMapping { seq<pair> minimal; seq<pair> complete; ... }
      inline void read_type_map(const uint8_t *blob, size_t size, CompleteTypeMap &out)
      {
        Reader r(blob, size);
        r.seek(r.dheader()); // identifier_object_pair_minimal

        size_t complete_end = r.dheader();
        uint32_t count = r.u32();
        for (uint32_t i = 0; i < count; ++i)
        {
          TypeIdentifier id = read_type_identifier(r);
          size_t object_end = r.dheader(); // TypeObject (appendable union)
          uint8_t ek = r.u8();
          if (id.kind == EK_COMPLETE && ek == EK_COMPLETE)
          {
            out[id.hash] = read_complete_type_object(r);
          }
          r.seek(object_end);
        }
        r.seek(complete_end);
      }

      // TypeInformation (@mutable) { 0x1001: minimal, 0x1002: complete }
      // Returns the complete EquivalenceHash of the top-level type.
      inline bool read_top_level_hash(const uint8_t *blob, size_t size, EquivalenceHash &out)
      {
        Reader r(blob, size);
        size_t end = r.dheader();
        while (r.pos() + 4 <= end)
        {
          uint32_t em = r.u32();
          uint32_t member_id = em & 0x0FFFFFFFu;
          uint32_t lc = (em >> 28) & 0x7u;
          size_t member_len = 0;
          size_t member_start = 0;
          switch (lc)
          {
          case 0: member_len = 1; member_start = r.pos(); break;
          case 1: member_len = 2; member_start = r.pos(); break;
          case 2: member_len = 4; member_start = r.pos(); break;
          case 3: member_len = 8; member_start = r.pos(); break;
          case 4:
            member_len = r.u32();
            member_start = r.pos();
            break;
          default:
          {
            // LC 5..7: NEXTINT is part of the member.
            member_start = r.pos();
            uint32_t n = r.u32();
            member_len = (lc == 5 ? 4u : 0u) + static_cast<size_t>(n) * (lc == 7 ? 8u : 4u);
            r.seek(member_start);
            break;
          }
          }
          size_t member_end = member_start + member_len;
          if (member_id == 0x1002)
          {
            r.dheader();               // TypeIdentifierWithDependencies
            r.dheader();               // TypeIdentifierWithSize
            TypeIdentifier id = read_type_identifier(r);
            if (id.kind != EK_COMPLETE) return false;
            out = id.hash;
            return true;
          }
          r.seek(member_end);
        }
        return false;
      }

      class DescriptionBuilder
      {
      public:
        void add_blob(const uint8_t *map_blob, size_t map_size)
        {
          read_type_map(map_blob, map_size, complete_);
        }

        // Builds the description of `hash` and of everything it references.
        std::string add_struct(const EquivalenceHash &hash)
        {
          const CompleteType &ct = lookup(hash);
          if (ct.kind != TK_STRUCTURE)
          {
            throw std::runtime_error(
                "type blob: " + (ct.name.empty() ? std::string("a referenced type") : ct.name) +
                " is not a struct (enums and unions cannot be expressed as ROS 2 interfaces)");
          }
          const std::string ros_name = to_ros_type_name(ct.name);
          if (descriptions_.count(ros_name)) return ros_name;

          TypeDescription td;
          td.type_name = ros_name;
          descriptions_[ros_name] = td; // placeholder against cycles
          for (const auto &m : ct.members)
          {
            td.fields.push_back(Field{m.first, field_type(m.second)});
          }
          descriptions_[ros_name] = std::move(td);
          return ros_name;
        }

        const CompleteType *find_by_ros_name(const std::string &ros_name, EquivalenceHash &hash) const
        {
          for (const auto &kv : complete_)
          {
            if (kv.second.kind == TK_STRUCTURE && to_ros_type_name(kv.second.name) == ros_name)
            {
              hash = kv.first;
              return &kv.second;
            }
          }
          return nullptr;
        }

        TypeDescriptionMap &descriptions() { return descriptions_; }

      private:
        const CompleteType &lookup(const EquivalenceHash &hash) const
        {
          auto it = complete_.find(hash);
          if (it == complete_.end())
          {
            throw std::runtime_error("type blob: referenced type object missing");
          }
          return it->second;
        }

        const TypeIdentifier &resolve_alias(const TypeIdentifier &t) const
        {
          const TypeIdentifier *cur = &t;
          for (int depth = 0; cur->kind == EK_COMPLETE && depth < 32; ++depth)
          {
            const CompleteType &ct = lookup(cur->hash);
            if (ct.kind != TK_ALIAS) break;
            cur = &ct.alias_target;
          }
          return *cur;
        }

        FieldType base_type(const TypeIdentifier &raw)
        {
          const TypeIdentifier &t = resolve_alias(raw);
          FieldType ft;
          switch (t.kind)
          {
          case TK_BOOLEAN: ft.type_id = FT_BOOLEAN; break;
          case TK_BYTE: ft.type_id = FT_BYTE; break;
          case TK_INT8: ft.type_id = FT_INT8; break;
          case TK_UINT8: ft.type_id = FT_UINT8; break;
          case TK_INT16: ft.type_id = FT_INT16; break;
          case TK_UINT16: ft.type_id = FT_UINT16; break;
          case TK_INT32: ft.type_id = FT_INT32; break;
          case TK_UINT32: ft.type_id = FT_UINT32; break;
          case TK_INT64: ft.type_id = FT_INT64; break;
          case TK_UINT64: ft.type_id = FT_UINT64; break;
          case TK_FLOAT32: ft.type_id = FT_FLOAT; break;
          case TK_FLOAT64: ft.type_id = FT_DOUBLE; break;
          case TK_FLOAT128: ft.type_id = FT_LONG_DOUBLE; break;
          case TK_CHAR8: ft.type_id = FT_CHAR; break;
          case TK_CHAR16: ft.type_id = FT_WCHAR; break;
          case TI_STRING8_SMALL:
          case TI_STRING8_LARGE:
            ft.type_id = t.string_bound ? FT_BOUNDED_STRING : FT_STRING;
            ft.string_capacity = t.string_bound;
            break;
          case TI_STRING16_SMALL:
          case TI_STRING16_LARGE:
            ft.type_id = t.string_bound ? FT_BOUNDED_WSTRING : FT_WSTRING;
            ft.string_capacity = t.string_bound;
            break;
          case EK_COMPLETE:
            ft.type_id = FT_NESTED;
            ft.nested_type_name = add_struct(t.hash);
            break;
          default:
            throw std::runtime_error("type blob: member type not representable in ROS 2");
          }
          return ft;
        }

        FieldType field_type(const TypeIdentifier &raw)
        {
          const TypeIdentifier &t = resolve_alias(raw);
          if (t.kind == TI_PLAIN_ARRAY_SMALL || t.kind == TI_PLAIN_ARRAY_LARGE)
          {
            if (t.array_dims.size() != 1)
            {
              throw std::runtime_error("type blob: multi-dimensional arrays are not supported by ROS 2");
            }
            FieldType ft = base_type(*t.element);
            ft.type_id += FT_ARRAY_OFFSET;
            ft.capacity = t.array_dims[0];
            return ft;
          }
          if (t.kind == TI_PLAIN_SEQUENCE_SMALL || t.kind == TI_PLAIN_SEQUENCE_LARGE)
          {
            FieldType ft = base_type(*t.element);
            ft.type_id += t.sequence_bound ? FT_BOUNDED_SEQUENCE_OFFSET : FT_UNBOUNDED_SEQUENCE_OFFSET;
            ft.capacity = t.sequence_bound;
            return ft;
          }
          return base_type(t);
        }

        CompleteTypeMap complete_;
        TypeDescriptionMap descriptions_;
      };

      // ------------------------------------------------------------------
      // Access to the generated blobs (absent with an old lwrcl_cdr stub)
      // ------------------------------------------------------------------
      template <typename T, typename = void>
      struct has_type_blobs : std::false_type
      {
      };

      template <typename T>
      struct has_type_blobs<
          T, std::void_t<decltype(org::eclipse::cyclonedds::topic::TopicTraits<T>::type_map_blob()),
                         decltype(org::eclipse::cyclonedds::topic::TopicTraits<T>::type_map_blob_sz()),
                         decltype(org::eclipse::cyclonedds::topic::TopicTraits<T>::type_info_blob()),
                         decltype(org::eclipse::cyclonedds::topic::TopicTraits<T>::type_info_blob_sz())>>
          : std::true_type
      {
      };

      // Adds the type map of T; returns the ROS name of T's description.
      template <typename T>
      std::string add_type(DescriptionBuilder &builder)
      {
        if constexpr (has_type_blobs<T>::value)
        {
          using Traits = org::eclipse::cyclonedds::topic::TopicTraits<T>;
          const uint8_t *map_blob = Traits::type_map_blob();
          const unsigned int map_size = Traits::type_map_blob_sz();
          if (map_blob == nullptr || map_size == 0 || map_size == static_cast<unsigned int>(-1))
          {
            throw std::runtime_error("no XTypes type information was generated for this type");
          }
          builder.add_blob(map_blob, map_size);

          EquivalenceHash top{};
          const uint8_t *info_blob = Traits::type_info_blob();
          const unsigned int info_size = Traits::type_info_blob_sz();
          bool found = info_blob && info_size && info_size != static_cast<unsigned int>(-1) &&
                       read_top_level_hash(info_blob, info_size, top);
          if (!found)
          {
            if (!builder.find_by_ros_name(to_ros_type_name(Traits::getTypeName()), top))
            {
              throw std::runtime_error("top-level type not found in type information");
            }
          }
          return builder.add_struct(top);
        }
        else
        {
          (void)builder;
          throw std::runtime_error(
              "lwrcl_cdr was installed without type library support; "
              "re-run scripts/install_zenoh.sh (or install_zenoh_android.sh)");
        }
      }

      inline void add_service_event_info(TypeDescriptionMap &types)
      {
        if (!types.count("builtin_interfaces/msg/Time"))
        {
          types["builtin_interfaces/msg/Time"] = TypeDescription{
              "builtin_interfaces/msg/Time",
              {Field{"sec", FieldType{FT_INT32, 0, 0, ""}},
               Field{"nanosec", FieldType{FT_UINT32, 0, 0, ""}}}};
        }
        types["service_msgs/msg/ServiceEventInfo"] = TypeDescription{
            "service_msgs/msg/ServiceEventInfo",
            {Field{"event_type", FieldType{FT_UINT8, 0, 0, ""}},
             Field{"stamp", FieldType{FT_NESTED, 0, 0, "builtin_interfaces/msg/Time"}},
             Field{"client_gid", FieldType{FT_UINT8 + FT_ARRAY_OFFSET, 16, 0, ""}},
             Field{"sequence_number", FieldType{FT_INT64, 0, 0, ""}}}};
      }

      inline std::mutex &registry_mutex()
      {
        static std::mutex m;
        return m;
      }

      inline std::unordered_map<std::string, std::string> &registry()
      {
        static std::unordered_map<std::string, std::string> r;
        return r;
      }

      inline bool find_registered(const std::string &key, std::string &out)
      {
        std::lock_guard<std::mutex> lock(registry_mutex());
        auto it = registry().find(key);
        if (it == registry().end()) return false;
        out = it->second;
        return true;
      }

      inline void warn_unknown_hash(const std::string &type_name, const char *why)
      {
        static std::mutex m;
        static std::unordered_set<std::string> warned;
        std::lock_guard<std::mutex> lock(m);
        if (warned.insert(type_name).second)
        {
          std::cerr << "[lwrcl/zenoh] cannot compute RIHS01 type hash for " << type_name << " (" << why
                    << "); using a zero hash. lwrcl peers still interoperate, rmw_zenoh_cpp peers will not."
                    << std::endl;
        }
      }

      template <typename T>
      std::string compute_message_hash()
      {
        DescriptionBuilder builder;
        const std::string name = add_type<T>(builder);
        return rihs01(name, builder.descriptions());
      }

      template <typename RequestT, typename ResponseT>
      std::string compute_service_hash()
      {
        DescriptionBuilder builder;
        const std::string req = add_type<RequestT>(builder);
        const std::string resp = add_type<ResponseT>(builder);
        const std::string suffix = "_Request";
        if (req.size() <= suffix.size() || req.compare(req.size() - suffix.size(), suffix.size(), suffix) != 0)
        {
          throw std::runtime_error("request type name does not end with _Request: " + req);
        }
        const std::string srv = req.substr(0, req.size() - suffix.size());
        const std::string evt = srv + "_Event";

        TypeDescriptionMap &types = builder.descriptions();
        add_service_event_info(types);
        types[evt] = TypeDescription{
            evt,
            {Field{"info", FieldType{FT_NESTED, 0, 0, "service_msgs/msg/ServiceEventInfo"}},
             Field{"request", FieldType{FT_NESTED + FT_BOUNDED_SEQUENCE_OFFSET, 1, 0, req}},
             Field{"response", FieldType{FT_NESTED + FT_BOUNDED_SEQUENCE_OFFSET, 1, 0, resp}}}};
        types[srv] = TypeDescription{
            srv,
            {Field{"request_message", FieldType{FT_NESTED, 0, 0, req}},
             Field{"response_message", FieldType{FT_NESTED, 0, 0, resp}},
             Field{"event_message", FieldType{FT_NESTED, 0, 0, evt}}}};
        return rihs01(srv, types);
      }

      template <typename T>
      const char *raw_type_name()
      {
        const char *n = org::eclipse::cyclonedds::topic::TopicTraits<T>::getTypeName();
        return n ? n : "";
      }
    } // namespace type_hash_detail

    // Overrides the hash used for a DDS type name (e.g. "my_pkg::msg::dds_::Foo_"
    // or, for services, "my_pkg::srv::dds_::Bar_"). Only needed for types whose
    // generated code carries no XTypes type information.
    inline void register_type_hash(const std::string &dds_type_name, const std::string &rihs01_hash)
    {
      std::lock_guard<std::mutex> lock(type_hash_detail::registry_mutex());
      type_hash_detail::registry()[dds_type_name] = rihs01_hash;
    }

    // RIHS01 hash of message type T.
    template <typename T>
    std::string type_hash(const std::string &dds_type_name)
    {
      std::string registered;
      if (type_hash_detail::find_registered(dds_type_name, registered)) return registered;

      static const std::pair<std::string, std::string> computed = []() {
        try
        {
          return std::make_pair(type_hash_detail::compute_message_hash<T>(), std::string());
        }
        catch (const std::exception &e)
        {
          return std::make_pair(unknown_type_hash(), std::string(e.what()));
        }
      }();
      if (!computed.second.empty())
      {
        type_hash_detail::warn_unknown_hash(dds_type_name, computed.second.c_str());
      }
      return computed.first;
    }

    // RIHS01 hash of a service made of RequestT/ResponseT.
    template <typename RequestT, typename ResponseT>
    std::string service_type_hash(const std::string &dds_service_type_name)
    {
      std::string registered;
      if (type_hash_detail::find_registered(dds_service_type_name, registered)) return registered;

      static const std::pair<std::string, std::string> computed = []() {
        try
        {
          return std::make_pair(type_hash_detail::compute_service_hash<RequestT, ResponseT>(), std::string());
        }
        catch (const std::exception &e)
        {
          return std::make_pair(unknown_type_hash(), std::string(e.what()));
        }
      }();
      if (!computed.second.empty())
      {
        type_hash_detail::warn_unknown_hash(dds_service_type_name, computed.second.c_str());
      }
      return computed.first;
    }
  } // namespace zenoh_compat
} // namespace lwrcl

#endif // LWRCL_ZENOH_TYPE_HASH_HPP_
