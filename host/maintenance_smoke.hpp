// Run from the project root with QT_QPA_PLATFORM=offscreen.
// Hardware access is limited to status and the read-only lost-reply test.
int smoke(QApplication& app){
    QTemporaryDir temp;
    if(!temp.isValid())return 1;
    Window w(temp.path());w.show();
    auto capture=[&](QString n){
        app.processEvents();
        if(!w.grab().scaledToWidth(970,Qt::SmoothTransformation).save(temp.filePath(n+".png")))return false;
        return true;
    };
    auto wait=[&](){
        QElapsedTimer t;t.start();
        while(!w.job.isEmpty() && t.elapsed()<30000){
            app.processEvents(QEventLoop::AllEvents,50);QThread::msleep(10);
        }
        qInfo()<<w.caption<<w.runName->text()<<w.buffer.right(125);
        return w.job.isEmpty();
    };
    w.query();
    if(!wait() || !w.dev || !capture("overview"))return 2;
    auto original=*w.dev;
    if(original.version=="1.7" && original.reason=="confirmed" && original.generation=="25"){
        // This bench's real readback with an earlier status prefix.
        const auto key="A-6-7-22-"+inspect(catalog.front()).token;
        const QString prefix="BOOT slot=A phase=STABLE generation=22 reason=normal fault=0 reset_flags=0C000000\n"
            "G431 v1.6 uptime_ms=123 session=0 state=IDLE bytes=0/0 result=0\n"
            "CAN rx=7 tx_queued=4 lost=0 failed=0 |\n"
            "PASS CAN install, trial health check and durable confirmation\n";
        if(installedSnapshot(prefix,key) || !installedSnapshot(prefix+w.buffer,key) ||
           installedSnapshot(prefix+w.buffer,"A-6-7-21-0") ||
           installedSnapshot(prefix+w.buffer,"A-6-7-22-0"))return 16;
        qInfo()<<"PASS post-install parse ignores pre-install status, rejects partial or mismatched readback";
    }
    w.actions.at(0)->click();
    if(!wait() || !w.dev || !w.buffer.contains("PASS"))return 3;
    w.nav[1]->setChecked(true);
    if(w.pages->currentIndex()!=1)return 17;
    for(int i=0;i<catalog.size();i++){
        w.pick->setCurrentIndex(i);w.preflight();
        if(!w.validated || (original.version=="1.7" && w.write->isEnabled()))return 4;
        if(original.version=="1.6" && original.stable() && original.slot=="A" &&
           w.write->isEnabled()!=(i==0))return 14;
        if(original.version=="1.7" && (original.checks.size()!=2 ||
           original.versions!=QStringList{"v1.6","v1.7"}))return 15;
        auto p=catalog[i];auto sample=original;
        sample.slot=slot(p.minor-1);sample.version="1."+QString::number(p.minor-1);
        sample.phase="STABLE";sample.reason="normal";sample.fault=0;sample.generation="27";sample.session="IDLE";
        if(guard(sample,p,*w.validated).isEmpty()!=p.mode.isEmpty())return 5;
        sample.phase="TRIAL";
        if(!guard(sample,p,*w.validated).isEmpty())return 6;
        if(!i && !capture("package"))return 7;
    }
    w.nav[2]->click();
    for(int i=0;i<4;i++){
        w.example->setCurrentIndex(i);w.demo->click();
        if(w.nav[1]->isEnabled() || !wait() || w.runName->text().contains("异常"))return 8;
        if(i==1 && (w.buffer.count("ACK_MISSING")!=2 || !capture("demo")))return 9;
        if(!w.dev || w.dev->generation!=original.generation || w.dev->slot!=original.slot)return 10;
    }
    if(w.height()>780 || w.log->height()<130)return 13;
    w.nav[3]->click();
    if(w.list->count()!=12 || !w.details->toPlainText().contains("SIM_STOP") || !capture("history"))return 11;
    w.nav[0]->click();
    if(w.activity->isVisible() || w.write->isEnabled())return 12;
    temp.setAutoRemove(false);
    qInfo()<<"PASS Qt smoke, 6 packages, 4 simulations, 12 records, read-only CAN. Evidence:"<<temp.path();
    return 0;
}
