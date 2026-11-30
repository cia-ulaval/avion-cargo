GPIO_PINS=(6 13 19 26 20 21)
./scripts/run-with-gpio-cleanup.sh "${GPIO_PINS[@]}" -- poetry run run_payload_manual --config config/payload_manual_v0.json
