function diff_att = AttDiff2D( att1, att2 )

    diff_att = att1 - att2;
    while numel( find( diff_att > pi | diff_att < -pi ) ) ~= 0
        diff_att( diff_att > pi ) = diff_att( diff_att > pi ) - 2 * pi;
        diff_att( diff_att < -pi ) = diff_att( diff_att < -pi ) + 2 * pi;
    end

end