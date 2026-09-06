# Offline maps

`gps.sh` draws the vehicle on a map. The tiles come from the network the
first time and from disk after that — so an area you have driven before works
with no network at all, which is the case that matters on a vehicle.

To prepare an area **before** you go:

```bash
./scripts/setup/assets/map_download.sh "Bandung"
./scripts/setup/assets/map_download.sh "Jawa Barat" --zoom 10-15
./scripts/setup/assets/map_download.sh "Cimahi" --layer satellite
./scripts/setup/assets/map_download.sh --bbox -6.99,107.55,-6.87,107.72 --zoom 12-17
```

Then:

```bash
./scripts/run/module/gps.sh --offline
```

`--offline` never reaches for the network at all. A tile that is not cached is
drawn as an empty square rather than waited for.

---

## Read this before downloading a province

**Tile count quadruples with every zoom level.** This is the whole reason the
script counts first and asks.

| Range | Tiles (city-sized) | Size | Time | What you get |
|---|---:|---:|---|---|
| z10–14 | ~1 500 | ~30 MB | seconds | enough to see where you are |
| **z10–16** | **~25 000** | **~400 MB** | **minutes** | **streets legible — usually this** |
| z10–18 | ~400 000 | ~6 GB | hours | individual buildings |

The script refuses outright above 200 000 tiles. That is not caution, it is the
[tile usage policy](https://operations.osmfoundation.org/policies/tiles/): OSM's
servers are donated and forbid bulk downloading. It fetches **one tile at a
time** with a pause, for the same reason.

> For an area larger than a city, run your own tile server from a
> [Geofabrik extract](https://download.geofabrik.de/). That is what they are for,
> and it is faster than scraping anyway.

---

## Two layers

| | Source | Attribution |
|---|---|---|
| `map` *(default)* | OpenStreetMap | © OpenStreetMap contributors |
| `satellite` | Esri World Imagery | Imagery © Esri |

They cache **separately**, under `~/.cache/ugv/tiles/<layer>/`. Sharing one
directory would serve a satellite tile for a map request at the same
coordinates, and the picture would simply be wrong with nothing to indicate it.

Downloading one does not download the other. Switch in the window with the
**Satellite** button or `M`.

---

## Where it lives

```
~/.cache/ugv/tiles/
├── map/<z>/<x>/<y>.png
└── satellite/<z>/<x>/<y>.png
```

Plain PNG in the standard slippy-map layout, so anything else that reads that
layout can use the same cache. Delete a subdirectory to re-fetch it; the
downloader skips what is already there, so re-running after a failure fills only
the gaps.

To see how much you have:

```bash
du -sh ~/.cache/ugv/tiles/*
find ~/.cache/ugv/tiles -name '*.png' | wc -l
```

---

## Searching without a network

The search box does two different things, and only one of them needs the
network:

| Input | Needs network |
|---|---|
| `-6.935, 107.650` | **no** — parsed directly |
| `Pindad` | yes — [Nominatim](https://nominatim.org/) geocoding |

So with `--offline`, paste coordinates. A place name will say
`search needs the network` rather than hanging.

---

## Copying a cache to the vehicle

The cache is just files. Prepare it on a laptop with a good connection and copy
it across:

```bash
rsync -a ~/.cache/ugv/tiles/ ugv@vehicle:~/.cache/ugv/tiles/
```

Which is usually the right way round: the vehicle is the machine least likely to
have bandwidth, and most likely to need the map.
