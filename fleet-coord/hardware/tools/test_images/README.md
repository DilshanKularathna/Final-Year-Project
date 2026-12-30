# Still-image scanner sample

`apriltag_36h11_id_0.png` is a public sample sourced from AprilRobotics' `apriltag-imgs` repository. The Wikimedia Commons file page identifies it as AprilTag family 36h11, ID 0, and gives the source/licensing details: https://commons.wikimedia.org/wiki/File:AprilTag_36h11_ID_0_Cutout.png

Check the local still-image detector with:

```powershell
cd fleet-coord
.\.venv\Scripts\python.exe hardware\tools\find_tags.py --image hardware\tools\test_images\apriltag_36h11_id_0.png
```

Expected output includes `DICT_APRILTAG_36h11: ids [0]`. This checks file decoding and tag detection. It does not test the phone camera stream.
