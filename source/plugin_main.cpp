// plugin_main.cpp -- qkSDF: server registration
#include <lxsdk/lxu_meta.hpp>

namespace qksdf { void setupItemMeta(CLxMeta& root); }

namespace {
class CRoot : public CLxMetaRoot {
public:
    bool pre_init() override {
        qksdf::setupItemMeta(*this);
        return false;
    }
};
CRoot g_root;
} // namespace
