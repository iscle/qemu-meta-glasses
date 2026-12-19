/*
 * SAR2130P clock controller registers
 *
 * Generated from the register offsets in the Linux sar2130p clock drivers.
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

static const QcomClkEntry sar2130p_gcc_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x1 }, /* gcc_gpll0 */
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x2 }, /* gcc_gpll1 */
    { .type = QCOM_CLK_PLL, .reg = 0x4000, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x10 }, /* gcc_gpll4 */
    { .type = QCOM_CLK_PLL, .reg = 0x5000, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x20 }, /* gcc_gpll5 */
    { .type = QCOM_CLK_PLL, .reg = 0x7000, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x80 }, /* gcc_gpll7 */
    { .type = QCOM_CLK_PLL, .reg = 0x9000, .opmode = 0x4, .vote_reg = 0x62018, .vote_mask = 0x200 }, /* gcc_gpll9 */
    { .type = QCOM_CLK_RCG, .reg = 0x70004 }, /* gcc_ddrss_spad_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x74004 }, /* gcc_gp1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x75004 }, /* gcc_gp2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x76004 }, /* gcc_gp3_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x7b074 }, /* gcc_pcie_0_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x7b058 }, /* gcc_pcie_0_phy_rchng_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x9d070 }, /* gcc_pcie_1_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x9d054 }, /* gcc_pcie_1_phy_rchng_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x43010 }, /* gcc_pdm2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x28018 }, /* gcc_qupv3_wrap0_s0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x28150 }, /* gcc_qupv3_wrap0_s1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x28288 }, /* gcc_qupv3_wrap0_s2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x283c0 }, /* gcc_qupv3_wrap0_s3_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x284f8 }, /* gcc_qupv3_wrap0_s4_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x28630 }, /* gcc_qupv3_wrap0_s5_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e018 }, /* gcc_qupv3_wrap1_s0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e150 }, /* gcc_qupv3_wrap1_s1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e288 }, /* gcc_qupv3_wrap1_s2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e3c0 }, /* gcc_qupv3_wrap1_s3_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e4f8 }, /* gcc_qupv3_wrap1_s4_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2e630 }, /* gcc_qupv3_wrap1_s5_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x26018 }, /* gcc_sdcc1_apps_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x2603c }, /* gcc_sdcc1_ice_core_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x4902c }, /* gcc_usb30_prim_master_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x49044 }, /* gcc_usb30_prim_mock_utmi_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x49070 }, /* gcc_usb3_prim_phy_aux_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b094, .vote_reg = 0x62000, .vote_mask = 0x20000 }, /* gcc_aggre_noc_pcie_1_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x4908c }, /* gcc_aggre_usb3_prim_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x48004, .vote_reg = 0x62000, .vote_mask = 0x400 }, /* gcc_boot_rom_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x20034, .vote_reg = 0x62000, .vote_mask = 0x100000 }, /* gcc_cfg_noc_pcie_anoc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49088 }, /* gcc_cfg_noc_usb3_prim_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x81154 }, /* gcc_ddrss_gpu_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x36010 }, /* gcc_camera_hf_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x36014 }, /* gcc_camera_sf_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d098, .vote_reg = 0x62000, .vote_mask = 0x80000 }, /* gcc_ddrss_pcie_sf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x70000 }, /* gcc_ddrss_spad_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x37008 }, /* gcc_disp_hf_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x74000 }, /* gcc_gp1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x75000 }, /* gcc_gp2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x76000 }, /* gcc_gp3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x62000 }, /* gcc_gpu_gpll0_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x62000 }, /* gcc_gpu_gpll0_div_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9b010 }, /* gcc_gpu_memnoc_gfx_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9b018 }, /* gcc_gpu_snoc_dvm_gfx_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42030 }, /* gcc_iris_ss_hf_axi1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x70020 }, /* gcc_iris_ss_spd_axi1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b03c, .vote_reg = 0x62008, .vote_mask = 0x8 }, /* gcc_pcie_0_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b038, .vote_reg = 0x62008, .vote_mask = 0x4 }, /* gcc_pcie_0_cfg_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b02c, .vote_reg = 0x62008, .vote_mask = 0x2 }, /* gcc_pcie_0_mstr_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b054, .vote_reg = 0x62000, .vote_mask = 0x400000 }, /* gcc_pcie_0_phy_rchng_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b048, .vote_reg = 0x62008, .vote_mask = 0x10 }, /* gcc_pcie_0_pipe_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b020, .vote_reg = 0x62008, .vote_mask = 0x1 }, /* gcc_pcie_0_slv_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b01c, .vote_reg = 0x62008, .vote_mask = 0x20 }, /* gcc_pcie_0_slv_q2a_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d038, .vote_reg = 0x62000, .vote_mask = 0x20000000 }, /* gcc_pcie_1_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d034, .vote_reg = 0x62000, .vote_mask = 0x10000000 }, /* gcc_pcie_1_cfg_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d028, .vote_reg = 0x62000, .vote_mask = 0x8000000 }, /* gcc_pcie_1_mstr_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d050, .vote_reg = 0x62000, .vote_mask = 0x800000 }, /* gcc_pcie_1_phy_rchng_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d044, .vote_reg = 0x62000, .vote_mask = 0x40000000 }, /* gcc_pcie_1_pipe_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d01c, .vote_reg = 0x62000, .vote_mask = 0x4000000 }, /* gcc_pcie_1_slv_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9d018, .vote_reg = 0x62000, .vote_mask = 0x2000000 }, /* gcc_pcie_1_slv_q2a_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x4300c }, /* gcc_pdm2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x43004 }, /* gcc_pdm_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x43008 }, /* gcc_pdm_xo4_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9b008 }, /* gcc_qmip_gpu_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7b018, .vote_reg = 0x62000, .vote_mask = 0x800 }, /* gcc_qmip_pcie_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42014 }, /* gcc_qmip_video_cv_cpu_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42008 }, /* gcc_qmip_video_cvp_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x4204c }, /* gcc_qmip_video_lsr_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42010 }, /* gcc_qmip_video_v_cpu_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x4200c }, /* gcc_qmip_video_vcodec_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x33034, .vote_reg = 0x62008, .vote_mask = 0x40000 }, /* gcc_qupv3_wrap0_core_2x_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x33024, .vote_reg = 0x62008, .vote_mask = 0x80000 }, /* gcc_qupv3_wrap0_core_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2800c, .vote_reg = 0x62008, .vote_mask = 0x400000 }, /* gcc_qupv3_wrap0_s0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x28144, .vote_reg = 0x62008, .vote_mask = 0x800000 }, /* gcc_qupv3_wrap0_s1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2827c, .vote_reg = 0x62008, .vote_mask = 0x1000000 }, /* gcc_qupv3_wrap0_s2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x283b4, .vote_reg = 0x62008, .vote_mask = 0x2000000 }, /* gcc_qupv3_wrap0_s3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x284ec, .vote_reg = 0x62008, .vote_mask = 0x4000000 }, /* gcc_qupv3_wrap0_s4_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x28624, .vote_reg = 0x62008, .vote_mask = 0x8000000 }, /* gcc_qupv3_wrap0_s5_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x3317c, .vote_reg = 0x62010, .vote_mask = 0x8 }, /* gcc_qupv3_wrap1_core_2x_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x3316c, .vote_reg = 0x62010, .vote_mask = 0x1 }, /* gcc_qupv3_wrap1_core_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e00c, .vote_reg = 0x62010, .vote_mask = 0x10 }, /* gcc_qupv3_wrap1_s0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e144, .vote_reg = 0x62010, .vote_mask = 0x20 }, /* gcc_qupv3_wrap1_s1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e27c, .vote_reg = 0x62010, .vote_mask = 0x40 }, /* gcc_qupv3_wrap1_s2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e3b4, .vote_reg = 0x62010, .vote_mask = 0x80 }, /* gcc_qupv3_wrap1_s3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e4ec, .vote_reg = 0x62010, .vote_mask = 0x100 }, /* gcc_qupv3_wrap1_s4_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e624, .vote_reg = 0x62010, .vote_mask = 0x200 }, /* gcc_qupv3_wrap1_s5_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x28004, .vote_reg = 0x62008, .vote_mask = 0x100000 }, /* gcc_qupv3_wrap_0_m_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x28008, .vote_reg = 0x62008, .vote_mask = 0x200000 }, /* gcc_qupv3_wrap_0_s_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e004, .vote_reg = 0x62010, .vote_mask = 0x4 }, /* gcc_qupv3_wrap_1_m_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x2e008, .vote_reg = 0x62010, .vote_mask = 0x2 }, /* gcc_qupv3_wrap_1_s_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x26010 }, /* gcc_sdcc1_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x26004 }, /* gcc_sdcc1_apps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x26030 }, /* gcc_sdcc1_ice_core_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49018 }, /* gcc_usb30_prim_master_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49028 }, /* gcc_usb30_prim_mock_utmi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49024 }, /* gcc_usb30_prim_sleep_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49060 }, /* gcc_usb3_prim_phy_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49064 }, /* gcc_usb3_prim_phy_com_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x49068 }, /* gcc_usb3_prim_phy_pipe_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42018 }, /* gcc_video_axi0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x42024 }, /* gcc_video_axi1_clk */
    { .type = QCOM_CLK_GDSC, .reg = 0x8d204 }, /* hlos1_vote_mm_snoc_mmu_tbu_hf0_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x8d054 }, /* hlos1_vote_mm_snoc_mmu_tbu_sf0_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x8d05c }, /* hlos1_vote_turing_mmu_tbu0_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x8d060 }, /* hlos1_vote_turing_mmu_tbu1_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x7b004, .vote_reg = 0x62200, .vote_mask = 0x1 }, /* pcie_0_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x7c000, .vote_reg = 0x62200, .vote_mask = 0x8 }, /* pcie_0_phy_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x9d004, .vote_reg = 0x62200, .vote_mask = 0x2 }, /* pcie_1_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x9e000, .vote_reg = 0x62200, .vote_mask = 0x10 }, /* pcie_1_phy_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x49004 }, /* usb30_prim_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x60018 }, /* usb3_phy_gdsc */
    /* Not in the Linux driver; TrustZone sets it before it uses the GPU */
    { .type = QCOM_CLK_POWER_VOTE, .reg = 0x95000 },
    /* only in the clock tables of the boot firmware */
    { .type = QCOM_CLK_RCG, .reg = 0x4600c },
    { .type = QCOM_CLK_RCG, .reg = 0x51018 },
    { .type = QCOM_CLK_RCG, .reg = 0x5402c },
    { .type = QCOM_CLK_RCG, .reg = 0x54158 },
    { .type = QCOM_CLK_RCG, .reg = 0x5601c },
    { .type = QCOM_CLK_RCG, .reg = 0x58154 },
    { .type = QCOM_CLK_RCG, .reg = 0x5b00c },
    { .type = QCOM_CLK_RCG, .reg = 0x84044 },
    { .type = QCOM_CLK_RCG, .reg = 0x84170 },
    { .type = QCOM_CLK_RCG, .reg = 0x8429c },
    { .type = QCOM_CLK_RCG, .reg = 0x843c8 },
    { .type = QCOM_CLK_RCG, .reg = 0x844f4 },
    { .type = QCOM_CLK_RCG, .reg = 0x86034 },
    { .type = QCOM_CLK_RCG, .reg = 0x86164 },
    { .type = QCOM_CLK_RCG, .reg = 0x86294 },
    { .type = QCOM_CLK_RCG, .reg = 0x93014 },
    { .type = QCOM_CLK_RCG, .reg = 0x9b01c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x10000, .vote_reg = 0xe0000, .vote_mask = 0x8 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x21004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x21010 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2a004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c01c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c028 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c02c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c030 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c034 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c038 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c044 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c050 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c05c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c068 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c074 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c2e0 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2c2e4 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2d004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2d008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2d028 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x2d02c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x30004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x30008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x31000 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x31004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x35008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x36004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x36008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x3600c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x37004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x46004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x46008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x47008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x4b008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x4b028 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x4c008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x51014 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x54004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x54008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x54020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x54024 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x55004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x55008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x56010 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x56014 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x59008, .vote_reg = 0x5900c, .vote_mask = 0x1 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x5e004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x5e008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x5f004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x5f008 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x84020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x84028 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8402c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x84030 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x84034 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x86020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8a014 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x92004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x94004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x9b004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0xa0004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0xad014 },
    { .type = QCOM_CLK_BRANCH, .reg = 0xad020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0xb0138 },
    { .type = QCOM_CLK_BRANCH, .reg = 0xb026c },
    { .type = QCOM_CLK_BRANCH, .reg = 0xb027c },
};

static const QcomClkEntry sar2130p_dispcc_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0, .opmode = 0x4 }, /* disp_cc_pll0 */
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4 }, /* disp_cc_pll1 */
    { .type = QCOM_CLK_RCG, .reg = 0x82e8 }, /* disp_cc_mdss_ahb_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8108 }, /* disp_cc_mdss_byte0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8124 }, /* disp_cc_mdss_byte1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x81bc }, /* disp_cc_mdss_dptx0_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8170 }, /* disp_cc_mdss_dptx0_link_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x818c }, /* disp_cc_mdss_dptx0_pixel0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x81a4 }, /* disp_cc_mdss_dptx0_pixel1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8220 }, /* disp_cc_mdss_dptx1_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8204 }, /* disp_cc_mdss_dptx1_link_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x81d4 }, /* disp_cc_mdss_dptx1_pixel0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x81ec }, /* disp_cc_mdss_dptx1_pixel1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8284 }, /* disp_cc_mdss_dptx2_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8238 }, /* disp_cc_mdss_dptx2_link_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8254 }, /* disp_cc_mdss_dptx2_pixel0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x826c }, /* disp_cc_mdss_dptx2_pixel1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x82d0 }, /* disp_cc_mdss_dptx3_aux_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x82b4 }, /* disp_cc_mdss_dptx3_link_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x829c }, /* disp_cc_mdss_dptx3_pixel0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8140 }, /* disp_cc_mdss_esc0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8158 }, /* disp_cc_mdss_esc1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x80d8 }, /* disp_cc_mdss_mdp_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x80a8 }, /* disp_cc_mdss_pclk0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x80c0 }, /* disp_cc_mdss_pclk1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x80f0 }, /* disp_cc_mdss_vsync_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0xe05c }, /* disp_cc_sleep_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0xe03c }, /* disp_cc_xo_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0xe058 }, /* disp_cc_mdss_accu_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xa020 }, /* disp_cc_mdss_ahb1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x80a4 }, /* disp_cc_mdss_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8028 }, /* disp_cc_mdss_byte0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x802c }, /* disp_cc_mdss_byte0_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8030 }, /* disp_cc_mdss_byte1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8034 }, /* disp_cc_mdss_byte1_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8058 }, /* disp_cc_mdss_dptx0_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x804c }, /* disp_cc_mdss_dptx0_crypto_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8040 }, /* disp_cc_mdss_dptx0_link_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8048 }, /* disp_cc_mdss_dptx0_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8050 }, /* disp_cc_mdss_dptx0_pixel0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8054 }, /* disp_cc_mdss_dptx0_pixel1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8044 }, /* disp_cc_mdss_dptx0_usb_router_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8074 }, /* disp_cc_mdss_dptx1_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8070 }, /* disp_cc_mdss_dptx1_crypto_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8064 }, /* disp_cc_mdss_dptx1_link_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x806c }, /* disp_cc_mdss_dptx1_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x805c }, /* disp_cc_mdss_dptx1_pixel0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8060 }, /* disp_cc_mdss_dptx1_pixel1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8068 }, /* disp_cc_mdss_dptx1_usb_router_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x808c }, /* disp_cc_mdss_dptx2_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8088 }, /* disp_cc_mdss_dptx2_crypto_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8080 }, /* disp_cc_mdss_dptx2_link_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8084 }, /* disp_cc_mdss_dptx2_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8078 }, /* disp_cc_mdss_dptx2_pixel0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x807c }, /* disp_cc_mdss_dptx2_pixel1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x809c }, /* disp_cc_mdss_dptx3_aux_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x80a0 }, /* disp_cc_mdss_dptx3_crypto_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8094 }, /* disp_cc_mdss_dptx3_link_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8098 }, /* disp_cc_mdss_dptx3_link_intf_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8090 }, /* disp_cc_mdss_dptx3_pixel0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8038 }, /* disp_cc_mdss_esc0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x803c }, /* disp_cc_mdss_esc1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xa004 }, /* disp_cc_mdss_mdp1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x800c }, /* disp_cc_mdss_mdp_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xa010 }, /* disp_cc_mdss_mdp_lut1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8018 }, /* disp_cc_mdss_mdp_lut_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xc004 }, /* disp_cc_mdss_non_gdsc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8004 }, /* disp_cc_mdss_pclk0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8008 }, /* disp_cc_mdss_pclk1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xc00c }, /* disp_cc_mdss_rscc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xc008 }, /* disp_cc_mdss_rscc_vsync_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xa01c }, /* disp_cc_mdss_vsync1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8024 }, /* disp_cc_mdss_vsync_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0xe074 }, /* disp_cc_sleep_clk */
    { .type = QCOM_CLK_GDSC, .reg = 0x9000 }, /* mdss_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0xb000 }, /* mdss_int2_gdsc */
};

static const QcomClkEntry sar2130p_gpucc_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0, .opmode = 0x4 }, /* gpu_cc_pll0 */
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4 }, /* gpu_cc_pll1 */
    { .type = QCOM_CLK_RCG, .reg = 0x9474 }, /* gpu_cc_ff_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x9318 }, /* gpu_cc_gmu_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x93ec }, /* gpu_cc_hub_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x911c }, /* gpu_cc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9120 }, /* gpu_cc_crc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x914c }, /* gpu_cc_cx_ff_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x913c }, /* gpu_cc_cx_gmu_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9004 }, /* gpu_cc_cxo_aon_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9144 }, /* gpu_cc_cxo_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x90bc }, /* gpu_cc_gx_gmu_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x93e8 }, /* gpu_cc_hub_aon_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9148 }, /* gpu_cc_hub_cx_int_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x9150 }, /* gpu_cc_memnoc_gfx_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x7000 }, /* gpu_cc_hlos1_vote_gpu_smmu_clk */
    /*
     * Not in Linux: that has a switch for its power too, and the secure world
     * and the hypervisor have their own votes for both.
     */
    { .type = QCOM_CLK_GDSC, .reg = 0x7004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x5000 },
    { .type = QCOM_CLK_GDSC, .reg = 0x5004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x6000 },
    { .type = QCOM_CLK_GDSC, .reg = 0x6004 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x9134 }, /* gpu_cc_sleep_clk */
    { .type = QCOM_CLK_GDSC, .reg = 0x9108 }, /* gpu_cx_gdsc */
    { .type = QCOM_CLK_GDSC, .reg = 0x905c }, /* gpu_gx_gdsc */
    { .type = QCOM_CLK_GDSC_HW_CTRL, .reg = 0x953c, .vote_reg = 0x9108 },
};


/* Not in Linux: from the modules and the device tree of Android */
static const QcomClkEntry sar2130p_videocc_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0, .opmode = 0x4 }, /* video_cc_pll0 */
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4 }, /* video_cc_pll1 */
    { .type = QCOM_CLK_RCG, .reg = 0x8000 }, /* video_cc_mvs0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8018 }, /* video_cc_mvs1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x8128 }, /* video_cc_sleep_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8064 }, /* video_cc_mvs0c_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8090 }, /* video_cc_mvs1c_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x80b8 }, /* video_cc_mvs0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x80e0 }, /* video_cc_mvs1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8140 }, /* video_cc_sleep_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x80f4 }, /* always on */
    { .type = QCOM_CLK_BRANCH, .reg = 0x8124 }, /* always on */
    { .type = QCOM_CLK_GDSC, .reg = 0x804c }, /* mvs0c */
    { .type = QCOM_CLK_GDSC, .reg = 0x8078 }, /* mvs1c */
    { .type = QCOM_CLK_GDSC, .reg = 0x80a4 }, /* mvs0 */
    { .type = QCOM_CLK_GDSC, .reg = 0x80cc }, /* mvs1 */
    /* Used by UEFI, for the clocks which are always on */
    { .type = QCOM_CLK_RCG, .reg = 0x8030 },
    { .type = QCOM_CLK_RCG, .reg = 0x810c },
};

static const QcomClkEntry sar2130p_camcc_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0, .opmode = 0x4 }, /* cam_cc_pll0 */
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4 }, /* cam_cc_pll1 */
    { .type = QCOM_CLK_PLL, .reg = 0x2000, .opmode = 0x4 }, /* cam_cc_pll2 */
    { .type = QCOM_CLK_PLL, .reg = 0x3000, .opmode = 0x4 }, /* cam_cc_pll3 */
    { .type = QCOM_CLK_PLL, .reg = 0x4000, .opmode = 0x4 }, /* cam_cc_pll4 */
    { .type = QCOM_CLK_PLL, .reg = 0x5000, .opmode = 0x4 }, /* cam_cc_pll5 */
    { .type = QCOM_CLK_PLL, .reg = 0x6000, .opmode = 0x4 }, /* cam_cc_pll6 */
    { .type = QCOM_CLK_RCG, .reg = 0x10018 }, /* cam_cc_fast_ahb_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x10148 }, /* cam_cc_slow_ahb_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x10278 }, /* cam_cc_bps_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x103cc }, /* cam_cc_ipe_nps_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x11018 }, /* cam_cc_ife_0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x11164 }, /* cam_cc_cphy_rx_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x12018 }, /* cam_cc_ife_1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13000 }, /* cam_cc_ife_lite_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x1313c }, /* cam_cc_ife_lite_csid_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x1327c }, /* cam_cc_jpeg_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x133d8 }, /* cam_cc_icp_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13514 }, /* cam_cc_cci_0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13644 }, /* cam_cc_cci_1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13774 }, /* cam_cc_cci_2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x138a4 }, /* cam_cc_cci_3_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x139ec }, /* cam_cc_csid_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13b24 }, /* cam_cc_camnoc_axi_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x13c6c }, /* cam_cc_qdss_debug_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x14018 }, /* cam_cc_xo_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x14148 }, /* cam_cc_sleep_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15000 }, /* cam_cc_mclk0_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15130 }, /* cam_cc_mclk1_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15260 }, /* cam_cc_mclk2_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15390 }, /* cam_cc_mclk3_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x154c0 }, /* cam_cc_mclk4_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x155f0 }, /* cam_cc_mclk5_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15720 }, /* cam_cc_mclk6_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15850 }, /* cam_cc_mclk7_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15980 }, /* cam_cc_csi0phytimer_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15ab8 }, /* cam_cc_csi1phytimer_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15bec }, /* cam_cc_csi2phytimer_clk_src */
    { .type = QCOM_CLK_RCG, .reg = 0x15d20 }, /* cam_cc_csi3phytimer_clk_src */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10144 }, /* cam_cc_bps_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10274 }, /* cam_cc_bps_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x103a4 }, /* cam_cc_bps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x103b0 }, /* cam_cc_cpas_bps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x104f8 }, /* cam_cc_ipe_nps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10504 }, /* cam_cc_cpas_ipe_nps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10508 }, /* cam_cc_ipe_pps_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1051c }, /* cam_cc_ipe_nps_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10520 }, /* cam_cc_ipe_nps_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x10524 }, /* cam_cc_ipe_pps_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x11144 }, /* cam_cc_ife_0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x11150 }, /* cam_cc_cpas_ife_0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x11154 }, /* cam_cc_ife_0_dsp_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x11160 }, /* cam_cc_ife_0_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x12144 }, /* cam_cc_ife_1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x12150 }, /* cam_cc_cpas_ife_1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x12154 }, /* cam_cc_ife_1_dsp_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x12160 }, /* cam_cc_ife_1_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1312c }, /* cam_cc_ife_lite_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13138 }, /* cam_cc_cpas_ife_lite_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13268 }, /* cam_cc_ife_lite_csid_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13274 }, /* cam_cc_ife_lite_cphy_rx_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13278 }, /* cam_cc_ife_lite_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x133a8 }, /* cam_cc_jpeg_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x133b4 }, /* cam_cc_jpeg_1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x133c0 }, /* cam_cc_jpeg_2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13504 }, /* cam_cc_icp_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13510 }, /* cam_cc_icp_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13640 }, /* cam_cc_cci_0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13770 }, /* cam_cc_cci_1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x138a0 }, /* cam_cc_cci_2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x139d0 }, /* cam_cc_cci_3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x139d4 }, /* cam_cc_cpas_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x139e0 }, /* cam_cc_cpas_fast_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13b18 }, /* cam_cc_csid_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13c50 }, /* cam_cc_camnoc_axi_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13c5c }, /* cam_cc_camnoc_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13c60 }, /* cam_cc_camnoc_dcd_xo_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13c64 }, /* cam_cc_camnoc_xo_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13d98 }, /* cam_cc_qdss_debug_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x13d9c }, /* cam_cc_qdss_debug_xo_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x14014 }, /* cam_cc_core_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x14274 }, /* cam_cc_sleep_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1427c }, /* cam_cc_drv_xo_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x14280 }, /* cam_cc_drv_ahb_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1512c }, /* cam_cc_mclk0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1525c }, /* cam_cc_mclk1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1538c }, /* cam_cc_mclk2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x154bc }, /* cam_cc_mclk3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x155ec }, /* cam_cc_mclk4_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1571c }, /* cam_cc_mclk5_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1584c }, /* cam_cc_mclk6_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x1597c }, /* cam_cc_mclk7_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15aac }, /* cam_cc_csi0phytimer_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15ab0 }, /* cam_cc_csiphy0_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15ab4 }, /* cam_cc_csid_csiphy_rx_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15be4 }, /* cam_cc_csi1phytimer_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15be8 }, /* cam_cc_csiphy1_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15d18 }, /* cam_cc_csi2phytimer_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15d1c }, /* cam_cc_csiphy2_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15e4c }, /* cam_cc_csi3phytimer_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x15e50 }, /* cam_cc_csiphy3_clk */
    { .type = QCOM_CLK_BRANCH, .reg = 0x14144 }, /* always on */
    { .type = QCOM_CLK_GDSC, .reg = 0x10004 }, /* bps */
    { .type = QCOM_CLK_GDSC, .reg = 0x103b8 }, /* ipe_0 */
    { .type = QCOM_CLK_GDSC, .reg = 0x11004 }, /* ife_0 */
    { .type = QCOM_CLK_GDSC, .reg = 0x12004 }, /* ife_1 */
    { .type = QCOM_CLK_GDSC, .reg = 0x14000 }, /* titan_top */
};
