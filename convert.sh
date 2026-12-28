cargo run -p rd3-vehicle-data --bin rd3_ac_export -- \
                                       --car $1 \
                                       --out packs/$2 \
                                       --pack-id $2 \
                                       --pack-name "$2" \
                                       --car-id $2 \
                                       --class $3
