for i=1:3
    if consig(i)>30000
        consig(i) = 30000;
    elseif consig(i)<-30000
        consig(i) = -30000;
    end
end

if consig(4)>20000
    consig(4) = 20000;
elseif consig(4)<-20000
    consig(4) = -20000;
end

for i=5:6
    if consig(i)>20000
        consig(i) = 20000;
    elseif consig(i)<-20000
        consig(i) = -20000;
    end
end