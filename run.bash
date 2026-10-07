#!/usr/bin/env bash
# Usage: ./run.bash [kin|dyn]
#   kin -> kinematic model ('ks'), dyn -> dynamic single track model ('st')
#   no argument -> keep the dynamic_model currently set in config/sim.yaml

case "$1" in
    kin) model='ks' ;;
    dyn) model='st' ;;
    "")  model='' ;;
    *)   echo "Usage: $0 [kin|dyn]" >&2; exit 1 ;;
esac

cd f1tenth_gym_ros || exit 1

if [ -n "$model" ]; then
    sed -i -E "s/^([[:space:]]*dynamic_model:[[:space:]]*)'[^']*'/\1'$model'/" config/sim.yaml
    echo "dynamic_model set to '$model'"
fi

docker compose down && docker compose up
