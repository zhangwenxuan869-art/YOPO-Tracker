# D2 可下载审查分包

先核验整包SHA256，再在新目录逐成员校验。元数据含所有重复和失败，原始子集有固定选择规则；完整长段像素仍在本机外盘。批量失败原帧全部纳入，不用子集估计总体准确率。

| 分包 | 成员 | 字节 | SHA256 |
|---|---:|---:|---|
| [metadata_S3_repeat_01.tar.xz](metadata_S3_repeat_01.tar.xz) | 71 | 29744664 | `c105c1191057596d26c91bdb9f49b9dc05917f94b3fffaee3ebdf34ddfcb7a31` |
| [metadata_S3_repeat_02.tar.xz](metadata_S3_repeat_02.tar.xz) | 71 | 27032648 | `1a318778439eb0599c6174d740aa4827e0dc939f1bc1b996e16339e39ed8434c` |
| [metadata_S3_repeat_03.tar.xz](metadata_S3_repeat_03.tar.xz) | 72 | 27312120 | `d536b918ddf689f00a3feee8123bcca54f276db9021eb45fb9f1b0bc04a53cd5` |
| [metadata_S3_repeat_04.tar.xz](metadata_S3_repeat_04.tar.xz) | 73 | 28167084 | `ceee9612fbc911b0e8b1d391f76e1c67b10f1f4ec6701432f1a244cb430e54a2` |
| [metadata_S3_repeat_05.tar.xz](metadata_S3_repeat_05.tar.xz) | 73 | 29624116 | `3acd5d9b6697fcf622d49c7d414f9e96e2d2513704afd26059f337b344002bc3` |
| [metadata_S1_repeat_01.tar.xz](metadata_S1_repeat_01.tar.xz) | 74 | 24148416 | `6b6ac0bb06535bdbbc32040ef3b2778b9dae2df9fec80e66df7a3d109a903755` |
| [metadata_S1_repeat_02.tar.xz](metadata_S1_repeat_02.tar.xz) | 75 | 24479436 | `3fffc65cbcb8867dd3cad910ca1e1350137e9b595dc1de93c08d84e3ddd07902` |
| [metadata_S1_repeat_03.tar.xz](metadata_S1_repeat_03.tar.xz) | 77 | 24306116 | `a3d9f3af0c41e746b1283e9f58e19e19d9f9de8804a2f47a54cd2f83d9512e1d` |
| [metadata_S1_repeat_04.tar.xz](metadata_S1_repeat_04.tar.xz) | 78 | 24139668 | `95476f0264b4a2e220a847881fe831e60829819d96a04ece7991c536bc683b96` |
| [metadata_S1_repeat_05.tar.xz](metadata_S1_repeat_05.tar.xz) | 79 | 25279764 | `a606baabb54e2812a919f5313c28f0dec0c51d119f7f35e5608fb3710b6dc06c` |
| [metadata_B3_repeat_01.tar.xz](metadata_B3_repeat_01.tar.xz) | 79 | 26888612 | `d60403bfe06693fc01e9ed1a1c19eccb3c122c979f7e380c979c54cb52e4e37c` |
| [metadata_B3_repeat_02.tar.xz](metadata_B3_repeat_02.tar.xz) | 80 | 26528376 | `a8c40da7019d611e3c535ed71457171d97c5635c1b52df78ad53f92adb7ee97e` |
| [metadata_B3_repeat_03.tar.xz](metadata_B3_repeat_03.tar.xz) | 81 | 26600952 | `d2b96721565472c950aa2716068ca319b7fa88903df2a5457d87ed647855c487` |
| [metadata_B3_repeat_04.tar.xz](metadata_B3_repeat_04.tar.xz) | 82 | 26376460 | `d41cafa1a9abf315b262705facd6a4978abaccad8e2378d842d6929cc0c06bef` |
| [metadata_B3_repeat_05.tar.xz](metadata_B3_repeat_05.tar.xz) | 82 | 25254312 | `569f320cfb89f1cb4a843de6b8cd41ab414704ae4b85b10c8ae773c2e0b4d1dd` |
| [metadata_P3_repeat_01.tar.xz](metadata_P3_repeat_01.tar.xz) | 86 | 26489144 | `65b83f3b0dcdb46c81c86a9a7e319f3d4a3a2ada4688162a97b4122b4eb4f060` |
| [metadata_P3_repeat_02.tar.xz](metadata_P3_repeat_02.tar.xz) | 86 | 25901168 | `4f92d02e44aef761b6d3bc03927cb8fef44239edaa0daabd3b85ca933a048beb` |
| [metadata_P3_repeat_03.tar.xz](metadata_P3_repeat_03.tar.xz) | 86 | 25266040 | `6c65f3616ddc272750c2bf535a1b8e3af74bb7c2ef4e325a6c21998f14853bca` |
| [metadata_P3_repeat_04.tar.xz](metadata_P3_repeat_04.tar.xz) | 86 | 21559020 | `2c7b0e65970b22bfcd90412a0b22682c5f382f21f22c23d395a1faf0bb19f0c9` |
| [metadata_P3_repeat_05.tar.xz](metadata_P3_repeat_05.tar.xz) | 87 | 23115500 | `8f3beff9f9dbf7ff86b777434f6b825b57378ac76b3a3cc9f21e7ab2d0a24696` |
| [metadata_stability_common.tar.xz](metadata_stability_common.tar.xz) | 58 | 53736024 | `9f274741c20038f7e6525c05d49fae112ac0d1450da2190a99b173bd58738674` |
| [metadata_stability_agent_0.tar.xz](metadata_stability_agent_0.tar.xz) | 10 | 50107776 | `175d9a56a51f631216795bc48989525ce50a447266ab3786d0cbb70e69ffeb8c` |
| [metadata_stability_agent_1.tar.xz](metadata_stability_agent_1.tar.xz) | 10 | 47099160 | `5e47bb24553a9caddc0c4361c1911ceb1427a402e6bc0407eb670adb91ee038a` |
| [metadata_stability_agent_2.tar.xz](metadata_stability_agent_2.tar.xz) | 10 | 46839636 | `985f9f3639607c156fde50688ef9aa82b07b0da9ac8a119c39af6d8fe8f75b0f` |
| [continuous_callback_drone_0.tar.xz](continuous_callback_drone_0.tar.xz) | 5 | 67636072 | `32d722b2e57123dc2337ffe379c3bba89f8d1ae4bc32637b6ecb4380987dda61` |
| [continuous_callback_drone_1.tar.xz](continuous_callback_drone_1.tar.xz) | 5 | 43192588 | `892b4d0154369f608a6249cab0310ee5396326b9fcdd656314ff4eb6b678cef5` |
| [continuous_callback_drone_2.tar.xz](continuous_callback_drone_2.tar.xz) | 5 | 24928228 | `34ca6ad0f9d530da2fc301f22150b35af33749ff585260d2f396290ee944757f` |
| [native_raw_three_source_review_1.tar.xz](native_raw_three_source_review_1.tar.xz) | 36 | 7767056 | `d1ef97d6f27679ae0903f828f9a2882a1df6c2322981d4653b20e0503ec4dba3` |
| [native_raw_three_source_review_2.tar.xz](native_raw_three_source_review_2.tar.xz) | 36 | 7305768 | `70d026c02751f6d98a8fab2170b7e20433f7891c786302c8b7628b8251a1209c` |
| [native_raw_three_source_review_3.tar.xz](native_raw_three_source_review_3.tar.xz) | 33 | 7399692 | `5931b07a59ea8a60aed25790826b06655345ff49d46200d5abcc6f3d714a73ff` |
| [fault_reset_common.tar.xz](fault_reset_common.tar.xz) | 35 | 2584756 | `88e0fe77680953212cad3c35891ce211617c8dc045a9a8ee11ce24de2577b799` |
| [fault_reset_agent_0.tar.xz](fault_reset_agent_0.tar.xz) | 11 | 61403440 | `3b23cd116e473d7b560be18fb6c1373003e8b62323a5ee2e8c4e2575cb4183d3` |
| [fault_reset_agent_1.tar.xz](fault_reset_agent_1.tar.xz) | 15 | 49799172 | `3be3416982137dde61c71bc59b45bc472531bf014f9aaac55fca36c87734a977` |
| [fault_reset_agent_2.tar.xz](fault_reset_agent_2.tar.xz) | 18 | 23435176 | `c38f64ea89d2ad28f29cf7ee78aa7d04e72383ce11f09741baf9e901bd2cd638` |
| [native_world_geometry.tar.xz](native_world_geometry.tar.xz) | 112 | 26779532 | `cc637ae5376f2f97af52fde88936d7289e7f4a2d061e96ebe7245287a95b933a` |
| [D1_complete_arrival_index.tar.xz](D1_complete_arrival_index.tar.xz) | 16 | 2000112 | `d18471c17fdc4abf0b624a74cec358f17dd91024a5d67e1a280a84064644a2d1` |

连续前缀为真实原回调、原始CDR、时钟和五输出；复位故障包注明早期集成时序，不能替代正式100ms性能结果。raw_review_groups.json为精确来源/轮次/捕获戳/原始文件映射。完整数值与性能分项CSV另在metrics/detailed_metrics.tar.xz。
