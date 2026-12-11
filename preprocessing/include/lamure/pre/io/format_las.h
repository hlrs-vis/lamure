#ifndef PRE_FORMAT_LAS_H_
#define PRE_FORMAT_LAS_H_

#include <lamure/pre/io/format_abstract.h>

namespace lamure { namespace pre {

class PREPROCESSING_DLL format_las : public format_abstract
{
public:
    format_las() : format_abstract() { has_color_ = true; }
protected:
    void read(const std::string &filename, surfel_callback_function callback) override;
    void write(const std::string &, buffer_callback_function) override;
};

} }
#endif
