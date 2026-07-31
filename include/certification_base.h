#ifndef CERTIFICATION_BASE_H
#define CERTIFICATION_BASE_H

#include "ap_types.h"

namespace avionics {

/**
 * @brief Base interface for certification related components
 */
class CertificationBase {
public:
    virtual ~CertificationBase() = default;

    /**
     * @brief Generate certification evidence for this component
     */
    virtual void generate_certification_evidence() const = 0;

    /**
     * @brief Check if component meets DAL requirements
     * @param level The DAL level to check against
     * @return true if requirements are met
     */
    virtual bool meets_dal_requirements(ap::DAL level) const = 0;
};

} // namespace avionics

#endif // CERTIFICATION_BASE_H
