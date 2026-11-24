# Poly Haven props for Factory V2

The Factory V2 scene references these native USD models and their 1K textures from this directory. The local asset files are sufficient for loading and rebuilding the geometry. All five are [CC0](https://polyhaven.com/license).

| Model | Author | Placement |
|---|---|---|
| [Hand Truck](https://polyhaven.com/a/hand_truck) | Mutanzom3D | Receiving dock beside the gate, with an authored static box collider |
| [Plastic Crate 02](https://polyhaven.com/a/plastic_crate_02) | PierreB3D | Loads inside receiving racks |
| [Power Box 01](https://polyhaven.com/a/power_box_01) | Rico Cilliers and Yann Kervran | Auxiliary distribution box between E01 and E02, on a bracket with conduit to the overhead cable tray |
| [Exterior Aircon Unit](https://polyhaven.com/a/exterior_aircon_unit) | Monsta3D | Two condenser housings mounted beyond the AHU lineup, outside the inspection corridor |
| [Barrel 02](https://polyhaven.com/a/Barrel_02) | Jorge Camacho | Service spill tray behind the bypass, with a static box collider per drum |

Downloaded through the public Poly Haven files API and verified against its MD5 entries. Texture references in the USDC layers were made relative to their packaged texture folders. The barrel roughness input uses the corresponding 1K JPEG listed by the API. The USD Preview Surface output is used for all five models. The duplicate MaterialX surface output was removed after it caused long shader compilation in Kit. Geometry and scale were retained.

Power Box 01 and Exterior Aircon Unit use the `usd.1k.usd` entries from the [Poly Haven files API](https://polyhaven.com/our-api). The original downloads and each texture passed their published MD5 check before conversion to local relative paths.
