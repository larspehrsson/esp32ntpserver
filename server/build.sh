
# Build the firmware and upload it over Ethernet (OTA). Run from the server/ folder.
# The OTA password is read from main/secrets.h; set OTA_HOST to target another device.

OTA_PASSWORD="$(sed -n 's/.*OTA_Password\[\][[:space:]]*=[[:space:]]*"\(.*\)";.*/\1/p' main/secrets.h 2>/dev/null)"
if [ -z "$OTA_PASSWORD" ]; then
  echo "OTA_Password not found in main/secrets.h (copy main/secrets.h.example to main/secrets.h first)" >&2
else
  source "$HOME/.espressif/tools/activate_idf_v5.5.4.sh"
  idf.py build && python3 tools/espota.py \
    -i "${OTA_HOST:-10.0.0.5}" \
    -p 3232 -P 3232 \
    -a "$OTA_PASSWORD" \
    -f build/sample_project.bin -r
fi
unset OTA_PASSWORD
