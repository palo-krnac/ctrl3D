#pragma once

#include <string>

#include "ctrl3d/core/Document.h"

// The native .ctrl3d file: the feature tree with its sketches, dimensions and
// parameters as JSON text. Geometry is not stored; it is rebuilt from the
// tree when the file is opened.
namespace ctrl3d::io {

inline constexpr int kFormatVersion = 1;

// The document as JSON text (UTF-8, indented).
std::string toJson(const core::Document& document);

// Builds a document from JSON text. On failure returns false, leaves
// 'document' untouched and puts a reason in English into 'error'.
bool fromJson(const std::string& text, core::Document& document, std::string& error);

// File versions of the above. Paths are UTF-8.
bool save(const core::Document& document, const std::string& path, std::string& error);
bool load(const std::string& path, core::Document& document, std::string& error);

// A title block layout (a template of one's own) as JSON text, and back; false and a reason
// in 'error' when the text is not one.
std::string titleLayoutToJson(const core::TitleLayout& layout);
bool titleLayoutFromJson(const std::string& text, core::TitleLayout& layout, std::string& error);

}  // namespace ctrl3d::io
