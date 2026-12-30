// SPDX-License-Identifier: GPL-2.0-only
#include <linux/module.h>

#include "spectra_module.h"

/* What the initcalls were in the 4.9 kernel, where these were separate drivers */
static int (*const components[])(void) = {
	cam_req_mgr_init,
	cam_sync_init,
	cam_smmu_init_module,
	cam_cpas_dev_init_module,
	cam_cdm_intf_init_module,
	cam_hw_cdm_init_module,
	cam_ife_csid170_init_module,
	cam_ife_csid_lite170_init_module,
	cam_vfe170_init_module,
	cam_vfe_lite170_init_module,
	cam_isp_dev_init_module,
	cam_res_mgr_init,
	cam_cci_init_module,
	cam_csiphy_init_module,
	cam_sensor_driver_init,
	cam_a5_init_module,
	cam_ipe_init_module,
	cam_bps_init_module,
	cam_icp_init_module,
	cam_req_mgr_late_init,
};

static int __init spectra_init(void)
{
	int i, rc;

	for (i = 0; i < ARRAY_SIZE(components); i++) {
		rc = components[i]();
		if (rc)
			pr_err("spectra_camera: %ps failed: %d\n",
			       components[i], rc);
	}
	return 0;
}

module_init(spectra_init);
MODULE_DESCRIPTION("SDM845 Spectra camera stack");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("DMA_BUF");
