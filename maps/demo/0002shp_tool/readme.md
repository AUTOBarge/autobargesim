# Adding a map region to AUTOBargeSim

AUTOBargeSim reads its maps from shapefiles. The script in this folder,
`0002shp.py`, creates them from inland electronic navigational charts (IENC),
which are published as `.000` files.

You only need this tool to add a new region. Albert canal, Gent area and Port of
Rotterdam are already included in `maps/demo/.shp/`.

## Requirements

- Python 3.6 or later
- [GDAL](https://gdal.org/) with its Python bindings (`osgeo`)
- The `GDAL_DATA` environment variable, set to the GDAL data folder. This is the
  folder that contains `s57objectclasses.csv`.

## 1. Get the charts

Download the `.000` files for your region from the waterway authority. Check the
licence before you share the charts or the shapefiles made from them.

| Region | Source |
|---|---|
| Flanders | [Visuris](https://www.visuris.be/Vaarkaarten) |
| Netherlands | [Rijkswaterstaat](https://www.vaarweginformatie.nl/) |
| Germany | [ELWIS](https://www.elwis.de/) |

To see which chart covers which area, open the files in
[OpenCPN](https://opencpn.org/).

Keep the original file names. They become part of the shapefile names, and the map
loader expects them to contain no underscores.

## 2. Convert the charts

The script converts one chart at a time.

1. Create an output folder, for example `maps/demo/.shp/My region/`. The script does
   not create it for you.
2. Edit these two lines at the top of `0002shp.py`:

   ```python
   input_name = "7V7ALBK1"               # chart file name, without .000
   output_dir = r"C:\path\to\My region"  # the folder from step 1
   ```

3. Run the script from the folder that contains the chart:

   ```
   python path/to/0002shp.py
   ```

4. Repeat steps 2 and 3 for each chart in the region.

To try it out, use one of the sample charts in the `000/` folder.

The last line of the output should be `output: 5 .shp files`, one for each layer:

| Layer | Content | Used for |
|---|---|---|
| `depare` | Water areas and their depths | Route planning, map display |
| `wtwaxs` | Waterway centre lines | Route planning, map display |
| `lndare` | Land areas | Checking the start and end points, map display |
| `bridge` | Bridges | Map display |
| `notmrk` | Notice marks (traffic signs) | Not loaded by the simulator |

A chart that lacks a layer, such as one with no bridges, gives fewer files. Depths
are read from the `DRVAL1` field, or from `SOUACC` if `DRVAL1` is missing.

## 3. Use the new region

No code changes are needed:

- `main.m`: answer `n` when asked whether to use the included maps, then enter the
  full path of your folder.
- `main_gui.m`: choose *Specify directory with shape files ...* and select your folder.

Then pick the start and end points on the map. The whole folder is loaded, so a large
region can take a long time the first time. Later runs use a cache.

**Optional:** if you use a region often, you can add it to the area menu by copying an
existing `case` in `switch areaChoice` (in `main.m` and `main_gui.m`) and adding its name
to the list of areas. This gives it default start and end points, and only the charts
around those points are loaded.

## Troubleshooting

| Problem | Solution |
|---|---|
| `output: 0 .shp files`, and the listed layers are only `DSID`, `Point`, `Line`, `Area` and `Meta` | GDAL cannot find the chart definitions. Set `GDAL_DATA` as described under Requirements. |
| `Failed to create file ... No such file or directory` | Create the output folder first. |
| `No module named 'osgeo'` | Install the GDAL Python bindings in the Python installation you are using. |
