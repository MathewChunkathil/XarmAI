cd /d/mathe/MTech/Projects/XarmAI
D=results/gui_v2/phase5
rm -rf $D/t768 $D/t1080 $D/l768 $D/l1080 $D/hc768
bash $D/run.sh tour 1366x768 t768 1
bash $D/run.sh learn 1366x768 l768 0
bash $D/run.sh tour 1920x1080 t1080 1
bash $D/run.sh learn 1920x1080 l1080 0
bash $D/run.sh hc 1366x768 hc768 1
echo alldone > $D/all.done
