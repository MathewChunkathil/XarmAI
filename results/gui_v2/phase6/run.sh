cd /d/mathe/MTech/Projects/XarmAI
SC=$1; VP=$2; OUT=$3
D=$PWD/results/gui_v2/phase6
export XARM_APP_TEST=1 XARM_APP_SCALE=1.0 XARM_APP_SCENARIO="$D/$SC.txt" XARM_APP_CUBES=1,2,3
rm -f $D/settings_$OUT.json
rm -rf $D/rec_$OUT $D/ses_$OUT
XARM_APP_REC_DIR="$D/rec_$OUT" XARM_APP_SESSION_DIR="$D/ses_$OUT" XARM_APP_NO_SCREEN=1 XARM_APP_VIEWPORT=$VP XARM_APP_SHOTS="$D/$OUT" XARM_APP_SETTINGS="$D/settings_$OUT.json" .venv/Scripts/python.exe -I scripts/sim_app.py > $D/$OUT.log 2>&1; echo "exit $?" >> $D/$OUT.log
