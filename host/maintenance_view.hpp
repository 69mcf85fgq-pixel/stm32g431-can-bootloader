#pragma once
#include "package_check.hpp"
#include "upgrade_guard.hpp"
#include <QtWidgets>
#include <optional>

namespace {
const QString ink="#172e42", muted="#53697d", teal="#007360", amber="#995214", red="#b62735";
const QString css=R"(
QWidget { color:#172e42; font:15px "Noto Sans CJK SC"; }
QWidget#base { background:#f2f6f9; }
QFrame#rail { background:#10293c; }
QFrame#sheet { background:white; border:1px solid #d7e2eb; border-radius:10px; }
QPushButton,QComboBox,QLineEdit { background:white; border:1px solid #bdcfde; border-radius:7px; padding:0 15px; min-height:42px; font-weight:500; }
QPushButton:hover,QComboBox:hover { background:#f0faf8; border-color:#008873; }
QPushButton:pressed { background:#dae8ef; }
QPushButton#go { background:#007561; color:white; border:1px solid #007561; font-weight:600; }
QPushButton#go:hover { background:#005e50; }
QPushButton#nav { text-align:left; border:1px solid transparent; padding-left:14px; background:transparent; color:#cfdeeb; border-radius:7px; min-height:46px; }
QPushButton#nav:checked { background:#205065;color:white; font-weight:600; }
QPushButton#nav:hover { background:#21485e; }
QPushButton:disabled,QPushButton#go:disabled { background:#e6edf1; color:#5a6f7f; border-color:#dce6ec; }
QPushButton:focus,QPushButton#go:focus,QPushButton#nav:focus,QComboBox:focus,QLineEdit:focus { border:2px solid #258bd7; }
QComboBox {min-width:220px;}
QComboBox QAbstractItemView {background:white;selection-background-color:#006c60;selection-color:white;}
QPlainTextEdit {background:#10293c; color:#dcedfa; border:0; border-radius:7px; padding:10px; font:13px "DejaVu Sans Mono";selection-background-color:#19698d;}
QListWidget { border:1px solid #dae4eb; border-radius:6px; background:#fff; }
QListWidget::item {padding:10px 12px;border-bottom:1px solid #e2edf2;}
QListWidget::item:selected {background:#def4ed; color:#00564b;}
QListWidget::item:hover {background:#eff5f8;}
QProgressBar {border:none;background:#e1eaf0;border-radius:4px;max-height:9px;}
QProgressBar::chunk {background:#008975;border-radius:4px;}
)";
QLabel* label(QString s={},int size=14,QString color=muted,int weight=400) {
    auto* l=new QLabel(s);
    l->setTextFormat(Qt::PlainText);
    l->setStyleSheet(QString("color:%1;font-size:%2px;font-weight:%3;").arg(color).arg(size).arg(weight));
    return l;
}
QPushButton* button(QString s,bool primary=false) {
    auto* b=new QPushButton(s);
    if(primary) b->setObjectName("go");
    b->setCursor(Qt::PointingHandCursor);
    return b;
}
QHBoxLayout* row(QBoxLayout* parent,int spacing=12) {
    auto* h=new QHBoxLayout; h->setSpacing(spacing);parent->addLayout(h);return h;
}
QVBoxLayout* sheet(QBoxLayout* parent,int stretch=0) {
    auto* card=new QFrame;card->setObjectName("sheet");
    parent->addWidget(card,stretch);
    auto* layout=new QVBoxLayout(card);layout->setContentsMargins(22,18,22,18);layout->setSpacing(12);
    return layout;
}
QPlainTextEdit* consoleBox() {
    auto* t=new QPlainTextEdit;t->setReadOnly(true);t->setMaximumBlockCount(700);
    t->setMinimumHeight(74);t->setAccessibleName("运行日志");return t;
}
QString readFile(const QString& path) {
    QFile f(path);
    return f.open(QIODevice::ReadOnly)?QString::fromUtf8(f.read(256*1024)):QString();
}
QRegularExpressionMatch match(const QString& text,const QString& re){
    return QRegularExpression(re,QRegularExpression::MultilineOption).match(text);
}
struct Device {
    QString slot,phase,version,generation,reason,flags,net,uptime,rx,tx,lost,failed,session;
    QStringList versions,checks;
    int fault=0;
    bool stable() const {return phase=="STABLE" && !fault && (reason=="normal" || reason=="confirmed" || reason=="rollback");}
};
std::optional<Device> snapshot(const QString& t) {
    auto b=match(t,R"(^BOOT slot=([AB]) phase=(STABLE|TRIAL|READY) generation=(\d+) reason=([\w-]+) fault=(\d+) reset_flags=([0-9A-F]{8})$)");
    auto v=match(t,R"(^G431 v(1\.[2-7]) uptime_ms=(\d+) session=\d+ state=(\w+) )");
    auto c=match(t,R"(^CAN rx=(\d+) tx_queued=(\d+) lost=(\d+) failed=(\d+) )");
    if(!b.hasMatch() || !v.hasMatch() || !c.hasMatch()) return {};
    Device d;
    d.slot=b.captured(1);d.phase=b.captured(2);d.generation=b.captured(3);
    d.reason=b.captured(4);d.fault=b.captured(5).toInt();d.flags=b.captured(6);
    d.version=v.captured(1);d.session=v.captured(3);
    auto seconds=v.captured(2).toULongLong()/1000;
    d.uptime=QString("%1 h %2 min").arg(seconds/3600).arg(seconds/60%60);
    d.rx=c.captured(1);d.tx=c.captured(2);d.lost=c.captured(3);d.failed=c.captured(4);
    d.net=match(t,R"(^SocketCAN (\S+),)").captured(1);
    if(d.net.isEmpty())d.net="USB";
    for(QString name:{"A","B"}) {
        auto m=match(t,"^SLOT "+name+R"( version=(\d+\.\d+) crc32c=([A-F0-9]{8}) valid=([01])$)");
        if(d.version=="1.7" && !m.hasMatch())return {};
        if(!m.hasMatch()){
            d.versions<<(d.slot==name?"v"+d.version:"");
        } else {
            const bool ok=m.captured(3)=="1";
            d.versions<<(ok?"v"+m.captured(1):"无效");
            d.checks<<(name+"  "+(ok?m.captured(2):"校验失败"));
        }
    }
    return d;
}
// Upgrade output starts with the old status. Only the complete snapshot
// after durable confirmation can describe the installed application.
std::optional<Device> installedSnapshot(const QString& text,const QString& ticket) {
    const QString marker="PASS CAN install, trial health check and durable confirmation\n";
    auto pos=text.lastIndexOf(marker);
    if(pos<0)return {};
    auto d=snapshot(text.mid(pos+marker.size()));
    if(!d || !d->stable() || d->reason!="confirmed")return {};
    try{
        const auto plan=upgrade::Plan::parse(ticket.section('-',0,3).toStdString());
        if(d->version!="1."+QString::number(plan.to) || d->slot!=(plan.target()?"B":"A") ||
           d->generation!=QString::number(plan.generation(3)))return {};
        if(plan.to==7 && (d->versions!=QStringList{"v1.6","v1.7"} ||
           d->checks.value(1)!="B  "+QString("%1").arg(ticket.section('-',4,4).toUInt(),8,16,QChar('0')).toUpper()))return {};
    }catch(const std::exception&){return {};}
    return d;
}
struct Package { QString file,mode; int minor; };
const QList<Package> catalog{
    {"inventory-b.bin","install-inventory",7},
    {"wide-a.bin","install-wide",6},{"imu-b.bin","install-imu",5},
    {"sample-a.bin","install-temp",4},{"app-b.bin","upgrade",3},{"app-a.bin","",2}
};
QString slot(int minor){return minor%2?"B":"A";}
struct Checked {QString crc,sha,token;int bytes;};
Checked inspect(const Package& p) {
    const auto path="build/ab/"+p.file;
    const auto bytes=package::read(path.toStdString(),LIMIT_BYTES);
    package::check(bytes,unsigned(p.minor%2),unsigned(p.minor));
    const auto data=QByteArray::fromRawData(reinterpret_cast<const char*>(bytes.data()),int(bytes.size()));
    const auto hash=QString::fromLatin1(QCryptographicHash::hash(data,QCryptographicHash::Sha256).toHex());
    if(!readFile("SHA256SUMS").split('\n').contains(hash+"  "+path))
        throw std::runtime_error("镜像与工程清单不一致，已阻止安装");
    auto n=get32(bytes.data()+bytes.size()-4);
    return {QString("%1").arg(n,8,16,QChar('0')).toUpper(),hash,QString::number(n),int(bytes.size())};
}
QString guard(const Device& d,const Package& p,const Checked& checked){
    if(!d.stable() || d.session=="RECEIVING" || !d.generation.toUInt() || p.mode.isEmpty() ||
       d.version!="1."+QString::number(p.minor-1) || d.slot!=slot(p.minor-1))return {};
    return QString("%1-%2-%3-%4-%5").arg(d.slot).arg(p.minor-1).arg(p.minor).arg(d.generation,checked.token);
}

// Single physical Flash bank with two logical slots. Diagram is proportional.
class FlashMap final:public QWidget {
public:
    QString active;
    QStringList versions;
    FlashMap(){setFixedHeight(98);setAccessibleName("Flash 分区，按容量比例绘制");}
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
        int edge=0;
        for(int i=0;i<4;i++){
            int end=(width()*std::array<int,4>{16,70,124,128}[i])/128;
            const bool running=(i==1 && active=="A") || (i==2 && active=="B");
            const bool app=i==1 || i==2;
            QRectF area(edge,7,end-edge-(i==3?0:4),57);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(running?"#007761":app?"#dfeaf1":i==0?"#28465c":"#e7ad50"));
            p.drawRoundedRect(area,5,5);
            if(i!=3) {
                auto f=font();f.setPixelSize(app?17:13);f.setBold(true);p.setFont(f);
                p.setPen(QColor(running || i==0?"white":"#344e62"));
                QString title=i==0?"引导区":QString("%1 槽    54 KiB").arg(i==1?"A":"B");
                if(app && !active.isEmpty()){
                    if(!versions.value(i-1).isEmpty())title+="   "+versions.value(i-1);
                    title+=running?"   ·  运行中":versions.value(i-1)=="无效"?"":"   ·  备用";
                }
                p.drawText(area,Qt::AlignCenter,title);
            }
            auto f=QFont("DejaVu Sans Mono");f.setPixelSize(12);p.setFont(f);
            p.setPen(QColor(muted));
            const char* addr[]={"0x08000000","0x08004000","0x08011800","0x0801F000"};
            p.drawText(QRect(i==3?width()-106:edge,68,106,26),
                       (i==3?Qt::AlignRight:Qt::AlignLeft)|Qt::AlignVCenter,addr[i]);
            edge=end;
        }
    }
};
} // namespace
