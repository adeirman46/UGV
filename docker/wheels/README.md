# docker/wheels

Wheels that `docker/deps/install_elevation_mapping.sh` installs from before it
asks PyPI. `scripts/setup/assets/vendor_elevation_mapping.sh` puts the CuPy
wheel (66 MB) here in parallel ranges, because one pip download over the
vehicle's 4G link takes minutes and restarts on a drop. Empty is fine: pip
then downloads it.
