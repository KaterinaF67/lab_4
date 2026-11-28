import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams['font.family']='DejaVu Sans'


def plots(directory='results_lr4'):
    folder=Path(directory)
    with (folder/'summary.csv').open(encoding='utf-8-sig',newline='') as f:
        data=list(csv.DictReader(f))
    names={'forged_grant':'Поддельное разрешение',
           'station_outage':'Отказ станции',
           'duplicate_award':'Повторное назначение'}
    for metric,title,filename in [
        ('completion_rate','Доля выполненных заказов','completion.png'),
        ('unsafe_actions','Принятые поддельные разрешения','unsafe.png'),
        ('redundant_acks','Лишние подтверждения назначения','duplicates.png'),
        ('offline_avoided','Выбор исправной станции после обнаружения отказа','avoided.png'),
        ('timeout_detections','Обнаружения отказа по тайм-ауту','detections.png'),
        ('reroutes','Перенаправления после отказа','reroutes.png'),
        ('messages','Всего сообщений','messages.png'),
        ('mean_delivery_ticks','Среднее время доставки','delivery.png'),
        ('emergency_recoveries','Аварийные восстановления','recoveries.png'),
        ('unauthorized_energy','Незаконно начисленная энергия (до отката)','unauthorized_energy.png')]:
        fig,ax=plt.subplots(figsize=(8,4.3))
        for j, protected in enumerate((False,True)):
            vals=[]
            for fault in names:
                row=next(r for r in data if r['fault']==fault
                         and r['protected'].lower()==str(protected).lower())
                vals.append(float(row[metric+'_mean']))
            ax.bar([i+(j-.5)*.36 for i in range(3)],vals,width=.35,
                   label='С защитой' if protected else 'Без защиты')
        ax.set_xticks(range(3),list(names.values()))
        ax.set_title(title)
        ax.legend()
        ax.grid(axis='y',alpha=.2)
        if metric=='completion_rate':ax.set_ylim(0,1.05)
        fig.tight_layout()
        fig.savefig(folder/filename,dpi=160)
        plt.close(fig)

if __name__=='__main__':plots()
