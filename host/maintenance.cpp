#include "maintenance_view.hpp"
namespace {
class Window final:public QWidget {
    QStackedWidget* pages=new QStackedWidget;
    QLabel *title=label("",26,ink,700), *mode=label("",14,teal,600);
    QLabel *connection=label("尚未读取",14,"#d9e8f0",600),*stamp=label("未连接",12,"#b2c7d4");
    QLabel *version=label("—",32,ink,700),*place=label(),*generation=label(),*last=label();
    QLabel* slotCheck=label("备用槽版本未读取",13);
    FlashMap* flash=new FlashMap;
    QLabel *info=label(),*hint=label(),*checkText=label(),*upgradeHint=label(),*runName=label();
    QVector<QLabel*> stats,steps;
    void stage(int index,bool stopped=false){
        for(int i=0;i<steps.size();++i){
            const auto color=i>index?"#eaf0f5":(i==index?(stopped?"#9b5412":"#007561"):"#d6f2ea");
            const auto fg=i==index?"white":i>index?"#53697d":"#00564b";
            steps[i]->setStyleSheet(QString("font-size:14px;font-weight:600;color:%1;background:%2;border-radius:6px;padding:8px;").arg(fg,color));
        }
    }
    QList<QPushButton*> actions,nav;
    QPushButton *refresh=button("刷新设备"),*write=button("安装到备用槽",true),*demo=button("开始演示",true);
    QComboBox *pick=new QComboBox,*example=new QComboBox;
    QProgressBar* progress=new QProgressBar;
    QPlainTextEdit *log=consoleBox(),*details=consoleBox();
    QLineEdit* key=new QLineEdit;
    QListWidget* list=new QListWidget;
    QWidget *activity=new QWidget;
    QProcess proc;
    std::optional<Device> dev;
    std::optional<Checked> validated;
    QString job,caption,buffer,historyRoot,expectation;
    bool simulation=false,writing=false;
    QByteArray pending;
    QElapsedTimer age;
    QTimer expiry;
    friend int smoke(QApplication&);
    QVBoxLayout* page(){
        auto* body=new QWidget;pages->addWidget(body);
        auto* layout=new QVBoxLayout(body);layout->setContentsMargins(0,0,0,0);layout->setSpacing(16);
        return layout;
    }
    void overview(){
        auto* v=page();
        auto* a=sheet(v);
        auto* hdr=row(a);
        hdr->addWidget(label("STM32G431CBU6",19,ink,700));hdr->addStretch();
        hdr->addWidget(last);
        auto* values=row(a,30);
        values->addWidget(version);values->addWidget(place);values->addWidget(generation);values->addStretch();
        auto* jump=button("检查固件",true);values->addWidget(jump);
        connect(jump,&QPushButton::clicked,[this]{nav[1]->click();});
        a->addWidget(flash);
        auto* legend=row(a);
        legend->addWidget(label("Flash  128 KiB     /     引导区  16 KiB     /     启动记录  4 KiB",13));
        legend->addStretch();legend->addWidget(slotCheck);
        auto* b=sheet(v);
        auto* t=row(b);t->addWidget(label("节点与通信",18,ink,600));t->addStretch();t->addWidget(info);
        auto* metrics=row(b,20);
        for(auto k:{"运行时间","接收帧","发送入队","丢帧","发送失败"}) {
            auto* col=new QVBoxLayout;col->setSpacing(4);
            auto* x=label("—",22,ink,600);stats<<x;
            col->addWidget(label(k,13));col->addWidget(x);
            metrics->addLayout(col,1);
        }
        auto* tools=sheet(v);
        auto* line=row(tools);line->addWidget(label("维护工具",18,ink,600));line->addStretch();
        auto* loss=button("测试丢回复恢复");auto* verify=button("只读复核");
        line->addWidget(loss);actions<<loss<<verify;
        connect(loss,&QPushButton::clicked,[this]{start("reconcile-test","查询恢复测试");});
        auto* plan=row(tools);key->setPlaceholderText("可选，填入升级日志里的计划编号，例如 B-5-6-19");
        key->setAccessibleName("原升级计划编号");plan->addWidget(key,1);plan->addWidget(verify);
        connect(verify,&QPushButton::clicked,[this]{
            QString k=key->text().trimmed();
            try {if(!k.isEmpty())upgrade::Plan::parse(k.toStdString());}
            catch(const std::exception& e){hint->setText(e.what());return;}
            start("reconcile","只读复核",k);
        });
        hint->setWordWrap(true);hint->setText("留空只检查当前启动状态。恢复测试会忽略一次回复，全程不写入设备。");
        tools->addWidget(hint);
        v->addStretch();
    }
    void packages(){
        auto* v=page();auto* a=sheet(v);
        auto* t=row(a);t->addWidget(label("本地固件包",18,ink,600));t->addStretch();t->addWidget(upgradeHint);
        auto* h=row(a);
        for(const auto& p:catalog) pick->addItem(QString("v1.%1    /    %2 槽    ·    %3").arg(p.minor).arg(slot(p.minor),p.file));
        pick->setAccessibleName("选择受支持的固件包");
        auto* check=button("预检固件");
        h->addWidget(pick,1);h->addWidget(check);h->addWidget(write);actions<<check;
        a->addWidget(checkText);checkText->setWordWrap(true);
        connect(pick,QOverload<int>::of(&QComboBox::currentIndexChanged),[this]{clearCheck();});
        connect(check,&QPushButton::clicked,[this]{preflight();});
        connect(write,&QPushButton::clicked,[this]{install();});
        clearCheck();
    }
    void examples(){
        auto* v=page();auto* a=sheet(v);
        auto* t=row(a);t->addWidget(label("离线节点    A  v1.2    →    B  v1.3",18,ink,600));
        t->addStretch();t->addWidget(label("与真实 CAN 隔离",14,amber,600));
        example->setAccessibleName("升级演示场景");
        example->addItems({"正常安装与确认","安装和确认回复均丢失","看门狗回滚","安装请求未送达"});
        auto* h=row(a);h->addWidget(example,1);h->addWidget(demo);actions<<demo;
        auto* help=label();help->setWordWrap(true);a->addWidget(help);
        const QStringList tips={"将真实固件包传给内存节点，观察暂存、试运行和确认。等待时间已加速。",
            "主机收不到两条控制回复，改查启动报告。观察安装和确认是否各只发一次。",
            "不发送确认命令。模拟看门狗复位，检查能否回到原来的 A 槽。",
            "请求没有到达节点。新版未进入试运行，主机应停止操作，确认次数应为 0。"};
        help->setText(tips[0]);
        connect(example,QOverload<int>::of(&QComboBox::currentIndexChanged),[this,help,tips](int i){
            help->setText(tips[i]);resetActivity();
        });
        connect(demo,&QPushButton::clicked,[this]{
            const QStringList cases={"normal","lost","rollback","blocked"};
            start("demo",example->currentText(),cases[example->currentIndex()]);
        });
    }
    void records(){
        auto* v=page();auto* a=sheet(v,1);
        auto* top=row(a);top->addWidget(label("本机操作记录",18,ink,600));top->addStretch();
        auto* dir=button("打开日志目录");top->addWidget(dir);
        connect(dir,&QPushButton::clicked,[this]{
            if(!QDesktopServices::openUrl(QUrl::fromLocalFile(historyRoot)))details->setPlainText(historyRoot);
        });
        auto* h=row(a);list->setFixedWidth(310);list->setAccessibleName("维护记录");
        h->addWidget(list);h->addWidget(details,1);
        connect(list,&QListWidget::currentItemChanged,[this](QListWidgetItem* it){
            if(it)details->setPlainText(readFile(it->data(Qt::UserRole).toString()));
        });
        a->addWidget(label("记录按本机保存顺序排列。板端日期仅供参考，升级计划编号可复制到设备总览进行复核。",13));
    }
    void loadHistory(){
        list->clear();details->setPlainText("暂无记录。刷新设备或运行演示后可查看。");
        QDir root(historyRoot);
        for(auto file:root.entryList({"*.log"},QDir::Files|QDir::NoSymLinks,QDir::Name|QDir::Reversed)){
            const auto path=root.filePath(file);
            auto* it=new QListWidgetItem(readFile(path).section('\n',0,1),list);
            it->setData(Qt::UserRole,path);
        }
        if(list->count())list->setCurrentRow(0);
    }
    void save(QString type,QString name,QString result,QString text){
        auto& dir=historyRoot;
        QDir root(dir);
        auto files=root.entryList({"*.log"},QDir::Files|QDir::NoSymLinks,QDir::Name);
        const auto id=files.isEmpty()?1:files.last().section('.',0,0).toULongLong()+1;
        const QString number=QString("%1").arg(id,8,10,QChar('0'));
        const auto message=QString("%1  ·  %2\n%3     %4\n\n%5").arg(type,name,
                  QDateTime::currentDateTime().toString("MM-dd  HH:mm:ss"),result,text).toUtf8();
        QSaveFile out(root.filePath(number+".log"));
        if(!out.open(QIODevice::WriteOnly) || out.write(message)!=message.size() || !out.commit())
            QMessageBox::warning(this,"记录未保存","无法写入日志目录，请检查磁盘空间和权限。");
    }
    void resetActivity(){
        progress->setValue(0);log->clear();stage(-1);
        runName->setText(pages->currentIndex()==2?"等待演示  ·  不会访问设备":"等待预检  ·  安装前需二次确认");
    }
    void clearCheck(){
        if(job.isEmpty() && pages->currentIndex()==1)resetActivity();
        validated.reset();write->setEnabled(false);
        upgradeHint->setText("仅允许逐版升级");
        checkText->setText("检查镜像头、链接地址、向量表、CRC32C 和本地 SHA-256 清单。预检不会写入设备。");
    }
    QString permit()const{
        if(!dev || !validated || !age.isValid() || age.elapsed()>=60000)return {};
        return guard(*dev,catalog.at(pick->currentIndex()),*validated);
    }
    void updateGate(){
        write->setEnabled(job.isEmpty() && !permit().isEmpty());
        if(!validated)return;
        if(!dev || age.elapsed()>=60000)upgradeHint->setText("请刷新设备并重新预检");
        else if(!permit().isEmpty())upgradeHint->setText("预检通过  ·  可安装");
        else if(dev->stable() && dev->version=="1.7")upgradeHint->setText("已是本地最高版本，禁止重写或降级");
        else upgradeHint->setText("当前状态或升级顺序不符，禁止写入");
    }
    void preflight(){
        clearCheck();resetActivity();
        const auto& p=catalog.at(pick->currentIndex());
        try{
            validated=inspect(p);
            checkText->setText(QString("镜像有效    %1 字节    /    CRC32C  %2    /    SHA-256  %3…")
                               .arg(validated->bytes).arg(validated->crc,validated->sha.left(14)));
            updateGate();
            stage(0);runName->setText("本地校验完成");
            log->setPlainText(p.file+"\n"+checkText->text()+"\nSHA-256  "+validated->sha+"\n"+upgradeHint->text());
        }catch(const std::exception& e){
            stage(0,true);checkText->setText(e.what());runName->setText("预检失败，已阻止安装");log->setPlainText(e.what());
        }
        save("本地预检",p.file,validated?"镜像通过":"失败",log->toPlainText());
    }
    void install(){
        const auto ticket=permit();
        if(ticket.isEmpty() || !job.isEmpty())return;
        const auto p=catalog.at(pick->currentIndex());
        auto reply=QMessageBox::warning(this,"确认写入 STM32G431",
            QString("当前 %1 槽 v%2，代次 %3\n将写入 %4 槽 v1.%5 并重启，期间请保持供电。\n%6\n确定安装？")
              .arg(dev->slot,dev->version,dev->generation,slot(p.minor)).arg(p.minor).arg(p.file),
              QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel);
        if(reply==QMessageBox::Yes)start(p.mode,"安装 "+p.file,ticket);
    }
    void display(){
        connection->setText(dev?"已读取  /  "+dev->net:"设备未确认");
        stamp->setText(dev?"读取于  "+QTime::currentTime().toString("HH:mm:ss"):"请检查 CAN 连接");
        flash->versions=dev?dev->versions:QStringList{};
        slotCheck->setText(dev && dev->checks.size()==2?"CRC32C     "+dev->checks.join("    /    "):"备用槽版本未读取");
        slotCheck->setStyleSheet("font-size:13px;color:"+(slotCheck->text().contains("失败")?red:muted));
        flash->active=dev?dev->slot:"";flash->update();
        version->setText(dev?"v"+dev->version:"—");
        place->setText(dev?dev->slot+" 槽   /   "+(dev->stable()?"已确认":dev->phase):"未获取启动报告");
        generation->setText(dev?"启动记录代次  "+dev->generation:"");
        last->setText(dev?QString("启动原因  %1    /    故障码  %2").arg(dev->reason).arg(dev->fault):"");
        info->setText(dev?dev->net+"   /   500 kbit/s   /   "+dev->session:"暂无数据");
        const QStringList data=dev?QStringList{dev->uptime,dev->rx,dev->tx,dev->lost,dev->failed}:QStringList{};
        for(int i=0;i<stats.size();i++)stats[i]->setText(data.value(i,"—"));
        if(dev){age.restart();expiry.start(60000);}else{age.invalidate();expiry.stop();}
        clearCheck();
    }
    void busy(bool on){
        for(auto* b:nav)b->setEnabled(!on);
        for(auto* b:actions)b->setEnabled(!on);
        for(auto* b:QList<QWidget*>{refresh,pick,example,key})b->setEnabled(!on);
        updateGate();
    }
    void start(QString cmd,QString name,QString arg={}){
        if(!job.isEmpty())return;
        simulation=cmd=="demo";
        writing=!simulation && cmd!="status" && cmd!="reconcile" && cmd!="reconcile-test";
        auto env=QProcessEnvironment::systemEnvironment();
        env.remove("K8C_UI_EXPECT");env.insert("K8C_STUDIO","1");
        if(writing){
            const auto& p=catalog.at(pick->currentIndex());
            try {
                if(cmd!=p.mode || arg.isEmpty() || permit()!=arg || inspect(p).sha!=validated->sha)
                    throw std::runtime_error("预检过期或镜像改变，请刷新并重新预检。");
            }catch(const std::exception& e){
                clearCheck();checkText->setText(e.what());writing=false;return;
            }
            env.insert("K8C_UI_EXPECT",arg);
        }
        job=cmd;caption=name;expectation=arg;buffer.clear();pending.clear();
        busy(true);resetActivity();stage(0);runName->setText(name+"  ·  正在运行");
        if(!simulation){
            hint->setText(name+"中，请稍候…");
            if(writing || cmd=="status"){dev.reset();display();connection->setText(writing?"正在安装":"正在读取");stamp->setText(writing?"请保持供电":"等待启动报告");}
        }
        proc.setProcessEnvironment(env);
        if(simulation)proc.start("./host/build/upgrade-demo",{"--demo",arg});
        else{
            QStringList args={"run.sh",cmd};
            if(cmd=="reconcile" && !arg.isEmpty())args<<arg;
            proc.start("/bin/bash",args);
        }
    }
    void line(QString s){
        if(simulation && s.startsWith("PASS real "))s.replace("PASS real ","PASS simulated ");
        buffer+=s+"\n";log->appendPlainText(s);
        auto a=match(s,R"(^ACK (\d+)/(\d+))");
        if(a.hasMatch() && a.captured(2).toInt()>0){
            progress->setValue(80*a.captured(1).toInt()/a.captured(2).toInt());
            runName->setText("传输至 RAM    "+s.mid(4)+" 字节");
        }else if(s.startsWith("BEGIN")){stage(1);runName->setText("开始暂存镜像");}
        else if(s.startsWith("PASS RAM") || s.startsWith("PASS reuse")){
            stage(2);progress->setValue(82);runName->setText("暂存完成，等待试运行");
        }else if(s.startsWith("ACK_MISSING"))runName->setText("回复缺失，正在只读核对");
        else if(s.contains("phase=TRIAL")){stage(3);progress->setValue(91);runName->setText("试运行  ·  检查节点健康状态");}
        else if(s.startsWith("Withholding"))runName->setText("未确认，等待看门狗回滚");
    }
    void read(bool end=false){
        pending+=proc.readAllStandardOutput();
        int pos;
        while((pos=pending.indexOf('\n'))>=0){
            line(QString::fromUtf8(pending.left(pos)).trimmed());pending.remove(0,pos+1);
        }
        if(end && !pending.isEmpty()){line(QString::fromUtf8(pending));pending.clear();}
    }
    void finish(int rc){
        if(job.isEmpty())return;
        read(true);
        bool ok=rc==0;
        QString outcome=ok?"完成":"未通过";
        QString tail=buffer.trimmed().section('\n',-1);
        if(job=="status"){
            if(ok)dev=snapshot(buffer);
            ok=dev.has_value();display();
            outcome=ok?dev->slot+"  v"+dev->version+"  "+dev->phase:"读取失败";
            hint->setText(ok?"留空只检查当前启动状态。恢复测试会忽略一次回复，全程不写入设备。":
                "读取失败  "+tail.left(75)+"   请查看维护记录。");
            if(pages->currentIndex()==1){stage(-1);runName->setText(outcome+"  ·  请重新预检");}
        }else if(simulation){
            const bool stop=expectation=="blocked",rollback=expectation=="rollback";
            ok=stop?(rc==3 && tail=="SIM_STOP install=1 confirm=0"):
                (ok && tail==QString("SIM_DONE install=1 confirm=%1").arg(rollback?0:1));
            outcome=!ok?"演示异常":stop?"已阻止安装":rollback?"已回滚至 A":"已确认 B 槽";
            runName->setText(outcome+(ok?QString("     /     安装请求 1 次，确认 %1 次").arg(stop||rollback?0:1):""));
            stage(!ok || stop?2:4,!ok || rollback || stop);
            if(ok && !stop)progress->setValue(100);
        }else if(writing){
            if(ok)dev=installedSnapshot(buffer,expectation);
            ok=ok && dev.has_value();
            outcome=ok?"已确认新版":"结果待复核";
            runName->setText(outcome+(ok?"  ·  回到总览查看分区":"  ·  请用计划编号只读复核，勿重复安装"));
            stage(4,!ok);
            if(ok){progress->setValue(100);display();}else{display();stamp->setText("请使用计划编号复核");}
            key->setText(expectation.section('-',0,3));
            hint->setText(runName->text());
        }else{
            hint->setText((ok?"":"需复核  ")+tail.left(88));
            auto live=match(buffer,R"(^READBACK slot=([AB]) phase=(\w+) generation=(\d+) v([\d.]+) )");
            if(!ok || (dev && (!live.hasMatch() || dev->slot!=live.captured(1) || dev->phase!=live.captured(2) ||
                       dev->generation!=live.captured(3) || dev->version!=live.captured(4)))){
                dev.reset();display();hint->setText(hint->text()+"    请刷新设备。");
            }
        }
        save(simulation?"离线演示":"真机",caption,outcome,buffer);
        job.clear();writing=false;busy(false);
    }
    void closeEvent(QCloseEvent* e)override{
        if(!job.isEmpty()){
            e->ignore();QToolTip::showText(mapToGlobal(rect().center()),"任务执行中，请等结束后关闭。",this);
        }else QWidget::closeEvent(e);
    }
public:
    explicit Window(QString root):historyRoot(root){
        setObjectName("base");setWindowTitle("G431 固件维护");setStyleSheet(css);resize(1170,720);
        setWindowIcon(QIcon("host/maintenance.svg"));
        auto* outer=new QHBoxLayout(this);outer->setContentsMargins(0,0,0,0);outer->setSpacing(0);
        auto* side=new QFrame;side->setObjectName("rail");side->setFixedWidth(199);outer->addWidget(side);
        auto* rail=new QVBoxLayout(side);rail->setContentsMargins(16,30,16,28);rail->setSpacing(10);
        auto* brand=row(rail,10);auto* logo=label();logo->setPixmap(windowIcon().pixmap(38,38));
        brand->addWidget(logo);brand->addWidget(label("G431",24,"white",700));brand->addStretch();
        rail->addWidget(label(" CAN   /   固件维护台",14,"#bcd7df",500));rail->addSpacing(26);
        auto* main=new QVBoxLayout;outer->addLayout(main,1);main->setContentsMargins(28,22,28,22);main->setSpacing(16);
        auto* top=row(main);
        top->addWidget(title);top->addStretch();top->addWidget(mode);top->addWidget(refresh);
        connect(refresh,&QPushButton::clicked,[this]{start("status","读取设备");});
        main->addWidget(pages);
        overview();packages();examples();records();
        activity->setParent(this);
        auto* out=new QVBoxLayout(activity);out->setContentsMargins(0,0,0,0);
        auto* panel=sheet(out);
        auto* flow=row(panel,6);
        for(QString title:{"01   预检","02   暂存","03   安装","04   试运行","05   结果复核"}){
            auto* item=label(title);item->setAlignment(Qt::AlignCenter);
            steps<<item;flow->addWidget(item,1);
        }
        panel->addWidget(runName);panel->addWidget(progress);panel->addWidget(log,1);
        progress->setRange(0,100);progress->setTextVisible(false);progress->setAccessibleName("升级进度");
        auto* group=new QButtonGroup(this);
        for(QString name:{"设备总览","固件升级","故障演示","维护记录"}){
            int i=nav.size();
            auto* b=button(QString("0%1     %2").arg(i+1).arg(name));b->setObjectName("nav");
            b->setCheckable(true);group->addButton(b);rail->addWidget(b);nav<<b;
            connect(b,&QPushButton::toggled,[this,i,name](bool checked){
                if(!checked)return;
                if(i==pages->currentIndex() && !title->text().isEmpty())return;
                title->setText(name);pages->setCurrentIndex(i);
                refresh->setVisible(i<2);
                if(i==1 || i==2) {
                    auto* layout=static_cast<QVBoxLayout*>(pages->widget(i)->layout());
                    layout->addWidget(activity,1);
                }
                activity->setVisible(i==1 || i==2);
                if(i==3)loadHistory();
                mode->setText(i==2?"离线演示    /    不写入真机":i==3?"本地日志":"真机    /    K8C");
                mode->setStyleSheet("font-size:14px;font-weight:600;color:"+(i==2?amber:teal));
                clearCheck();resetActivity();
            });
        }
        rail->addStretch();rail->addWidget(label("真机快照",13,"#9ebfcf"));rail->addWidget(connection);rail->addWidget(stamp);
        nav[0]->click();write->setEnabled(false);
        expiry.setSingleShot(true);expiry.setTimerType(Qt::PreciseTimer);
        connect(&expiry,&QTimer::timeout,[this]{stamp->setText("快照已过期，请刷新");updateGate();});
        proc.setProcessChannelMode(QProcess::MergedChannels);
        connect(&proc,&QProcess::readyReadStandardOutput,[this]{read();});
        connect(&proc,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),
                [this](int n,QProcess::ExitStatus s){finish(s==QProcess::NormalExit?n:-1);});
        connect(&proc,&QProcess::errorOccurred,[this](QProcess::ProcessError e){
            if(e==QProcess::FailedToStart){line(proc.errorString());finish(-1);}
        });
    }
    void query(){refresh->click();}
};
#include "maintenance_smoke.hpp"
} // namespace
int main(int argc,char** argv){
    QApplication app(argc,argv);
    if(argc==2 && QByteArray(argv[1])=="--smoke")return smoke(app);
    if(argc!=1)return 2;
    QString root=QDir::current().absoluteFilePath("logs/maintenance");
    if(!QDir().mkpath(root))return 1;
    QLockFile lock(root+"/ui.lock");
    if(!lock.tryLock()){
        QMessageBox::information(nullptr,"G431 固件维护","维护台已打开或日志目录不可写，请检查任务栏和权限。");
        return 1;
    }
    Window w(root);w.show();QTimer::singleShot(0,&w,&Window::query);
    return app.exec();
}
